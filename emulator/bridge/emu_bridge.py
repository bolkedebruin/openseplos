#!/usr/bin/env python3
"""Run seplos_emu with one UART bridged to a TCP socket.

The far end of the socket is a PC-side tool: fake_updater.py,
tools/blupdate.py --tcp, or a virtual serial port (e.g. a QEMU `usb-serial`
device in a VM running the Seplos PC tools). Its bytes reach the emulated
firmware's UART; the firmware's replies go back the same way. The bridge
connects to the socket (the tool listens) and reconnects when it drops.

Which UART (--uart):
  uart4   RS485 #1, the PC port of the C firmware V1.43l (answers at the
          DIP-switch address, 0 in the emulator). Default for C images.
  usart2  RS485 #2. The C firmware only answers address 0xE0 here; the Rust
          port currently runs its Modbus slave (address 0x01) on this UART.
          Default for ELF images.

This replaces the emulator's built-in Modbus master (ModbusDisplayLink) by
monkeypatching it, so seplos_emu.py itself is not modified.

Firmware update: the Seplos bootloader runs the application while the
flash page 0x0803D000 (its "application valid" marker) is programmed, and
waits for a download once it is erased. The bridge models that: it watches
the emulated flash controller, blanks a page the firmware erases, and when
the marker page is erased (C and Rust do it on Modbus 0x1519 = 0x55AA,
UpdateBMS "Online Upgrade"; Rust also after repeated failed starts) it
stops forwarding the UART and answers as the bootloader (bootloader_emu.py).
On the final WFG it programs the marker, writes the new image to
--boot-out (default ./updated.hex) and restarts the emulator with it, like
a real reboot into the new firmware. A firmware that acknowledges 0x1519
without erasing the marker would just restart: logged as a warning.

--can host:port also streams every CAN2 frame the firmware sends to a TCP
socket as "ID#HEX" lines (cansend format: 8 hex digits for an extended id),
e.g. to the virtual GX (venus/venus_gx.sh, port 2900). Frames coming back
(the GX's 0x305/0x307) go into CAN2's receive path (the emulator's
bxcan.py: filters, FIFOs, RX interrupts). This link has no bus timing: a
frame counts as sent at once, nothing needs to acknowledge it. For a real
bus -- acknowledge, arbitration, several boards, lock-step guest time --
use can_hub.py (seplos_emu --can-hub, can_scenario.py).

--clock-file PATH keeps "<guest ms> <epoch>" in PATH (the emulator's guest
clock, seplos_emu guest_ms), for a driver that waits in firmware time
(tools/app_parity.py). A firmware reset re-executes this process
(same command line): the bridge connects to --bridge again and the epoch
changes.

Usage (from emulator/, so the emulator's relative paths resolve; see
emulator/README.md for LIBUNICORN_PATH):

    cd emulator
    uv run --no-sync bridge/emu_bridge.py <firmware> \
        --bridge 127.0.0.1:9600 [--uart uart4|usart2] [--can 127.0.0.1:2900] \
        [other seplos_emu args...]
"""

import errno
import logging
import os
import socket
import sys
import time

log = logging.getLogger("bridge")

# A frame is released to the firmware when it looks complete (valid Modbus
# CRC, or a CR-terminated Seplos ASCII frame) or when the line has been quiet
# this long. TCP may split one serial frame across several segments, and the
# emulator raises IDLE as soon as bytes are pushed, so partial frames must
# not be released early.
GAP_S = 0.030
RECONNECT_S = 2.0


def _modbus_crc_ok(buf: bytes) -> bool:
    if len(buf) < 4:
        return False
    crc = 0xFFFF
    for b in buf[:-2]:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return buf[-2] == (crc & 0xFF) and buf[-1] == (crc >> 8)


def _frame_complete(buf: bytes) -> bool:
    if buf[:1] == b"~":
        return buf.endswith(b"\r")
    return _modbus_crc_ok(buf)


UART_BASES = {"usart2": 0x40004400, "uart4": 0x40004C00}


class TcpSerialLink:
    """Drop-in for display.ModbusDisplayLink.

    `uart_mode` is False so the emulator main loop only calls `poll()` each
    tick; this class moves bytes between the socket and the fork's C UART
    model at `base` itself (ctl_uart_rx_push / set_idle / tx_pop).
    """

    def __init__(self, usart, display_backend, uc, ctx_addr=0, slave_addr=0,
                 uart_mode=True, host=None, port=None, uart="usart2",
                 firmware=None, on_update=None):
        self.usart = usart
        self.display = display_backend
        self.uc = uc
        self.uart_mode = False
        self.base = UART_BASES[uart]
        self.uart = uart
        self._pending_fc = 0           # read by the emulator's trace logging
        self.host, self.port = host, port
        self.sock = None
        self._next_connect = 0.0
        self._rx = bytearray()
        self._rx_last = 0.0
        self.firmware = firmware
        self.on_update = on_update
        self.boot = None           # bootloader_emu.Bootloader once in boot mode
        self._boot_pending = False  # 0x1519 seen
        self._echo_sent = None      # time the firmware's 0x1519 echo went out
        self._warned = False
        log.info("%s bridged to tcp://%s:%d", uart.upper(), host, port)

    # -- connection ---------------------------------------------------------
    def _ensure_connected(self):
        if self.sock or time.monotonic() < self._next_connect:
            return
        self._next_connect = time.monotonic() + RECONNECT_S
        try:
            s = socket.create_connection((self.host, self.port), timeout=1.0)
        except OSError as e:
            log.debug("connect %s:%d failed: %s", self.host, self.port, e)
            return
        s.setblocking(False)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock = s
        log.info("connected to %s:%d",
                 self.host, self.port)

    def _drop(self, why):
        log.warning("bridge disconnected: %s", why)
        try:
            self.sock.close()
        except OSError:
            pass
        self.sock = None
        self._rx.clear()

    # -- emulator hooks -----------------------------------------------------
    def _poll_uart(self):
        """Firmware -> VM."""
        data = self.uc.ctl_uart_tx_pop(self.base)
        if not data or not self.sock:
            return
        data = bytes(data)
        if not baud_ok(self.base):
            log.info("BMS->(dropped, baud) %d B", len(data))
            return
        if self.boot:
            log.info("BMS->(dropped, boot mode) %d B", len(data))
            return
        log.info("BMS->PC %3d B %s", len(data), data.hex())
        if self._boot_pending and data[1:4] == b"\x10\x15\x19":
            self._echo_sent = time.monotonic()
            self._boot_pending = False
        try:
            self.sock.sendall(data)
        except OSError as e:
            self._drop(e)

    def poll(self):
        """VM -> firmware, then firmware -> VM."""
        clock_write()
        gpio_dump_check()
        if CAN_LINK.get("link") and EMU.get("emu"):
            CAN_LINK["link"].deliver(EMU["emu"].can2)
        self._ensure_connected()
        self._poll_uart()
        if not self.sock:
            return
        while True:
            try:
                chunk = self.sock.recv(4096)
            except BlockingIOError:
                break
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                self._drop(e)
                return
            if not chunk:
                self._drop("peer closed")
                return
            self._rx += chunk
            self._rx_last = time.monotonic()
        self._check_marker()
        if self.boot:
            self._poll_boot()
            return
        if self._rx and (_frame_complete(self._rx)
                         or time.monotonic() - self._rx_last > GAP_S):
            frame = bytes(self._rx)
            self._rx.clear()
            log.info("PC->BMS %3d B %s", len(frame), frame.hex())
            if not baud_ok(self.base):
                log.info("PC->(dropped, baud) %d B", len(frame))
                return
            if frame[1:4] == b"\x10\x15\x19" and frame[7:9] == b"\x55\xaa":
                log.info("PC asks for the bootloader (0x1519 = 0x55AA)")
                self._boot_pending = True
            self.uc.ctl_uart_rx_push(self.base, frame)
            self.uc.ctl_uart_set_idle(self.base)

    # -- emulated bootloader -------------------------------------------------
    def _check_marker(self):
        """Enter the bootloader once the marker page is erased: after the
        firmware's 0x1519 echo went out, or 2 s after the erase when there was
        no 0x1519 (the Rust boot-failure fallback)."""
        if self.boot or REAL_BOOT["on"]:
            return
        t = MARKER_ERASED.get("t")
        now = time.monotonic()
        if t is not None and (self._echo_sent is not None or now - t > 2.0):
            log.info("marker page 0x0803D000 erased (%s): the bootloader takes over",
                     "after 0x1519" if self._echo_sent is not None else "no 0x1519: boot-failure fallback")
            self._enter_boot()
        elif self._echo_sent is not None and now - self._echo_sent > 10.0 and not self._warned:
            self._warned = True
            log.warning("firmware acknowledged 0x1519 but did not erase the marker page "
                        "0x0803D000: the real bootloader would start the application again")

    def _enter_boot(self):
        from bootloader_emu import Bootloader
        seed = self.firmware if self.firmware and self.firmware.endswith((".hex", ".ehex")) else None
        self.boot = Bootloader(seed)
        self._boot_pending = False
        self._rx.clear()
        log.info("== now acting as the bootloader ==")

    def _poll_boot(self):
        buf = bytes(self._rx)
        while buf:
            if buf.startswith(b"~"):
                end = buf.find(b"\r")
                if end < 0:
                    break
                frame, buf = buf[:end + 1], buf[end + 1:]
            elif buf.startswith(b"::::"):
                # Complete by the LEN field: packet data may contain
                # 0D 0D 0D 0D itself (the Rust image does).
                if len(buf) < 11:
                    break
                total = 17 + int.from_bytes(buf[7:9], "big")
                if len(buf) < total:
                    break
                frame, buf = buf[:total], buf[total:]
            else:
                start = min([i for i in (buf.find(b"~"), buf.find(b"::::")) if i >= 0] or [len(buf)])
                log.warning("BOOT  skipping %d stray bytes", start)
                buf = buf[start:]
                continue
            reply = self.boot.feed(frame)
            if reply and self.sock:
                try:
                    self.sock.sendall(reply)
                except OSError as e:
                    self._drop(e)
                    return
            if self.boot.done and self.on_update:
                self.on_update(self.boot)
        self._rx = bytearray(buf)


MARKER_ERASED = {}  # {"t": monotonic time the firmware erased 0x0803D000}
# --seplos-bootloader (passed on to seplos_emu): the real bootloader code
# runs in the emulator, so the Python model (bootloader_emu) stays out.
REAL_BOOT = {"on": False}
# The host side's baud rate (UART4 / RS485-1: UpdateBMS, BMS-Studio, batlog).
HOST_BAUD = {"rate": 19200, "state": None}


def baud_ok(base):
    """Bytes only cross when the firmware's UART runs at the host's rate
    (within 3 %, as a real UART tolerates), computed from BRR and the
    emulated clock tree (seplos_emu.uart_baud). A firmware that got its
    clocks wrong is deaf here as on the board."""
    emu = EMU.get("emu")
    if emu is None:
        return True
    import seplos_emu
    b = seplos_emu.uart_baud(emu, base)
    ok = b is not None and abs(b / HOST_BAUD["rate"] - 1) <= 0.03
    state = (ok, round(b) if b else None)
    if state != HOST_BAUD["state"]:
        HOST_BAUD["state"] = state
        (log.info if ok else log.warning)("UART 0x%08X at %s baud: %s", base,
                 f"{b:.0f}" if b else "-", "matches the host" if ok
                 else f"host is {HOST_BAUD['rate']}: bytes dropped (deaf, as on the board)")
    return ok
def emu_ms():
    emu = EMU.get("emu")
    return emu.vcycles * 1000 // emu.cpu_freq if emu else 0


# --clock-file PATH: the emulator's guest time for a test driver (app_parity),
# so it can settle and time out in firmware time whatever the emulator's
# speed. The file holds "<emu_ms> <epoch>"; epoch changes when the process
# restarts (a firmware reset re-executes it and the guest clock starts again
# at 0). Written at most every 10 ms of wall time, atomically.
CLOCK = {"path": None, "ms": -1, "wall": 0.0, "epoch": time.time_ns()}


def clock_write():
    p = CLOCK["path"]
    if not p:
        return
    now, wall = emu_ms(), time.monotonic()
    if now == CLOCK["ms"] or wall - CLOCK["wall"] < 0.01:
        return
    CLOCK.update(ms=now, wall=wall)
    tmp = p + ".tmp"
    with open(tmp, "w") as f:
        f.write(f"{now} {CLOCK['epoch']}\n")
    os.replace(tmp, p)


GPIO_DUMP = {"at": [], "watch": False, "last": None, "rt_last": None}
KEY_PINS = [("A",10),("A",11),("D",0),("B",11),("E",12),("E",13),("E",9),("C",4),("C",5),
            ("D",11),("C",0),("C",3),("E",4),("E",5),("E",6),("C",13),("C",14),("C",15),
            ("E",8),("E",10),("E",11)]


def pin_desc(emu, port, pin):
    r = emu.gpio[port].regs
    cr = r.get(0, 0) | (r.get(4, 0) << 32)
    odr = r.get(0xC, 0)
    nib = (cr >> (4 * pin)) & 0xF
    mode, cnf = nib & 3, nib >> 2
    if mode == 0:
        desc = MODES[cnf]
        if cnf == 2:
            desc = "in-pull-" + ("up" if odr >> pin & 1 else "down")
    else:
        desc = ("out", "out-od", "af", "af-od")[cnf]
        if cnf < 2:
            desc += "-" + ("high" if odr >> pin & 1 else "low")
    return desc


def gpio_watch():
    emu = EMU.get("emu")
    if emu is None:
        return
    cur = {f"P{p}{n}": pin_desc(emu, p, n) for p, n in KEY_PINS}
    last = GPIO_DUMP["last"]
    if last != cur:
        ch = [f"{k}:{(last or {}).get(k,'-')}->{v}" for k, v in cur.items() if last is None or last[k] != v]
        log.info("WATCH t=%d ms %s", emu_ms(), " ".join(ch))
        GPIO_DUMP["last"] = cur
    rt = getattr(emu, "_rt_addr", 0x200033C0)
    try:
        b = bytes(emu.uc.mem_read(rt + 0x60, 0x10))
    except Exception:
        return
    if GPIO_DUMP.get("scen") and emu_ms() >= GPIO_DUMP["scen"][0]:
        at, name = GPIO_DUMP.pop("scen")
        emu.scenario_runner.start(name, emu_ms())
        log.info("SCENARIO %s started at %d ms", name, emu_ms())
    if not GPIO_DUMP.get("cfg_done") and emu_ms() > 1000:
        GPIO_DUMP["cfg_done"] = True
        cfg = 0x200032D0 if GPIO_DUMP.get("is_c") else 0x20000287
        c = bytes(emu.uc.mem_read(cfg, 0x60))
        import struct
        w = struct.unpack("<48H", c)
        log.info("CFG@%08X words 0x00..0x5E: %s", cfg, " ".join(f"{i*2:02X}={v}" for i, v in enumerate(w)))
    pk = GPIO_DUMP.get("poke")
    if pk and emu_ms() >= pk[2]:
        cfg = 0x200032D0 if GPIO_DUMP.get("is_c") else 0x20000287
        emu.uc.mem_write(cfg + pk[0], bytes([pk[1]]))
        log.info("POKE cfg+0x%02X=0x%02X at %d ms", pk[0], pk[1], emu_ms())
        GPIO_DUMP["poke"] = None
    dc = bytes(emu.uc.mem_read(rt + 0xDC, 1))[0]
    if dc != GPIO_DUMP.get("dc_last"):
        GPIO_DUMP["dc_last"] = dc
        log.info("DC t=%d ms rt+0xDC=%02X", emu_ms(), dc)
    if GPIO_DUMP.get("cells"):
        import struct
        c = struct.unpack("<16H", bytes(emu.uc.mem_read(rt + 0x24, 32)))
        key = (c[0], c[3], c[4])
        if key != GPIO_DUMP.get("cells_last"):
            GPIO_DUMP["cells_last"] = key
            pv = struct.unpack("<H", bytes(emu.uc.mem_read(rt, 2)))[0]
            i8b = struct.unpack("<h", bytes(emu.uc.mem_read(rt + 0x8B, 2)))[0]
            soc = struct.unpack("<H", bytes(emu.uc.mem_read(rt + 0x0A, 2)))[0]
            bal = struct.unpack("<H", bytes(emu.uc.mem_read(rt + 0x5E, 2)))[0]
            log.info("CELLS t=%d ms c1=%d c4=%d c5=%d pack=%d i=%d st=%02X soc=%d bal=%04X b68=%02X", emu_ms(), c[0], c[3], c[4], pv, i8b, b[0], soc, bal, b[8])
    if b != GPIO_DUMP["rt_last"]:
        GPIO_DUMP["rt_last"] = b
        log.info("RT t=%d ms rt+0x60..0x6F=%s (0x67=%02X)", emu_ms(), b.hex(" "), b[7])
MODES = {0: "analog", 1: "in-float", 2: "in-pull", 3: "?"}


def short_check():
    """--short-at <ms> <dur>: PA9 high (comparator), EXTI9 pending, IRQ 23."""
    sh = GPIO_DUMP.get("short")
    emu = EMU.get("emu")
    if not sh or emu is None:
        return
    now = emu_ms()
    if sh[0] is not None and now >= sh[0]:
        emu.gpio["A"].regs[0x08] |= 0x200
        emu.exti.regs[0x14] |= 0x200
        emu._run_isr_irq(23)
        log.info("SHORT PA9 high + EXTI9 pend at %d ms", now)
        sh[0], sh[2] = None, now + sh[1]
    elif sh[2] is not None and now >= sh[2]:
        emu.gpio["A"].regs[0x08] &= ~0x200
        log.info("SHORT PA9 low at %d ms", now)
        GPIO_DUMP["short"] = None


def afe_cut_check():
    """--afe-cut <ms>: detach the AFE (0x1A) from I2C bus 2, so it NACKs."""
    at = GPIO_DUMP.get("afe_cut")
    emu = EMU.get("emu")
    if at is None or emu is None or emu_ms() < at:
        return
    emu.i2c_bus2.slaves.pop(0x1A, None)
    log.info("AFECUT detached at %d ms", emu_ms())
    GPIO_DUMP["afe_cut"] = None


BLE_LINE = bytearray()


def usart3_dr_write(uc, access, address, size, value, user_data):
    BLE_LINE.append(value & 0xFF)
    if value & 0xFF == 0x0A or len(BLE_LINE) > 80:
        log.info("BLETX t=%d ms %r", emu_ms(), bytes(BLE_LINE))
        BLE_LINE.clear()


def peek_check():
    pk = GPIO_DUMP.get("peek")
    emu = EMU.get("emu")
    if not pk or emu is None or emu_ms() < pk[0]:
        return
    at, addr, n = pk
    b = bytes(emu.uc.mem_read(addr, n))
    log.info("PEEK t=%d ms 0x%08X: %s %r", emu_ms(), addr, b.hex(" "), b)
    GPIO_DUMP["peek"] = (at + 700, addr, n) if at < 12000 else None


def gpio_dump_check():
    """Log every port pin's configuration once, at --dump-gpio <ms>."""
    peek_check()
    short_check()
    afe_cut_check()
    if GPIO_DUMP["watch"]:
        gpio_watch()
    if not GPIO_DUMP["at"] or emu_ms() < GPIO_DUMP["at"][0]:
        return
    at = GPIO_DUMP["at"].pop(0)
    emu = EMU["emu"]
    log.info("GPIODUMP at %d ms (target %d)", emu_ms(), at)
    import struct as _st
    _rt = getattr(emu, "_rt_addr", 0x200033C0)
    _w = lambda o: _st.unpack("<H", bytes(emu.uc.mem_read(_rt + o, 2)))[0]
    log.info("TEMPS 12=%d 18=%d 1A=%d 44..4E=%s 54=%d 56=%d 75=%04X", _w(0x12), _w(0x18), _w(0x1A),
             [_w(0x44 + 2 * i) for i in range(8)], _w(0x54), _w(0x56), _w(0x75))
    mapr = int.from_bytes(bytes(emu.uc.mem_read(0x40010004, 4)), "little")
    log.info("AFIO MAPR=0x%08X (CAN2 remap bit22=%d, USART3 remap bits4-5=%d, SWJ bits24-26=%d)",
             mapr, mapr >> 22 & 1, mapr >> 4 & 3, mapr >> 24 & 7)
    for port in "ABCDE":
        r = emu.gpio[port].regs
        cr = r.get(0, 0) | (r.get(4, 0) << 32)
        odr = r.get(0xC, 0)
        pins = []
        for pin in range(16):
            nib = (cr >> (4 * pin)) & 0xF
            mode, cnf = nib & 3, nib >> 2
            if mode == 0:
                desc = MODES[cnf]
                if cnf == 2:
                    desc = "in-pull-" + ("up" if odr >> pin & 1 else "down")
            else:
                desc = ("out", "out-od", "af", "af-od")[cnf]
                if cnf < 2:
                    desc += "-" + ("high" if odr >> pin & 1 else "low")
            pins.append(f"P{port}{pin}={desc}")
        log.info("GPIO %s: %s", port, " ".join(pins))


EMU = {}            # {"uc": the emulator's Unicorn instance}
CAN_LINK = {}       # {"link": CanTcp} with --can


class CanTcp:
    """CAN2 TX frames -> TCP "ID#HEX" lines; reconnects as needed.

    The emulator runs several times slower than real time, so a 1 s frame
    cycle takes longer than the GX's 5 s battery timeout. A thread therefore
    re-sends the latest frame of every ID once per real second, like a real
    BMS cycling through its set. Values still change at emulator speed.
    """

    def __init__(self, host, port):
        import threading
        self.addr = (host, port)
        self.sock = None
        self._next = 0.0
        self._rx = b""
        self._seen = set()
        self.latest = {}
        self.inbox = []         # frames from the GX, for the emulator thread
        self.lock = threading.Lock()
        threading.Thread(target=self._repeat, daemon=True).start()

    def _repeat(self):
        while True:
            time.sleep(1.0)
            with self.lock:
                for line in list(self.latest.values()):
                    self._send_locked(line)

    def _connect(self):
        if self.sock or time.monotonic() < self._next:
            return
        self._next = time.monotonic() + RECONNECT_S
        try:
            self.sock = socket.create_connection(self.addr, timeout=1.0)
            self.sock.setblocking(False)
            log.info("CAN2 streaming to %s:%d", *self.addr)
        except OSError:
            self.sock = None

    def send(self, line):
        """`line`: the frame in cansend format ("351#..", "18FF5001#..")."""
        with self.lock:
            self.latest[line.split("#")[0]] = line
            self._send_locked(line)

    def _send_locked(self, line):
        self._connect()
        if not self.sock:
            return
        try:
            self.sock.sendall(f"{line}\n".encode())
            self._drain()
        except OSError as e:
            log.warning("CAN link dropped: %s", e)
            self.sock.close()
            self.sock = None

    def _drain(self):
        try:
            self._rx += self.sock.recv(4096)
        except BlockingIOError:
            return
        *lines, self._rx = self._rx.split(b"\n")
        for line in lines:
            cid = line.split(b"#")[0]
            if cid not in self._seen:  # log each GX frame ID once
                self._seen.add(cid)
                log.info("CAN from GX: %s", line.decode())
            self.inbox.append(line.decode())

    def deliver(self, can):
        """In the emulator thread: the GX's frames into the controller's
        receive path (filters, FIFO, RX interrupt)."""
        if not self.inbox:
            return
        import bxcan
        with self.lock:
            lines, self.inbox = self.inbox, []
        for line in lines:
            try:
                can.receive(bxcan.Frame.from_line(line))
            except ValueError:
                log.warning("CAN from GX: bad line %r", line)


# Stand-in for the STM32F105 system-memory bootloader (0x1FFFB000, 18 KB):
# its vector table as AN2606 Table 32 gives it per version, the rest
# "b ." (0xE7FE). The first instruction fetched there logs the CPU state,
# the pins and the clock, then the emulator exits.
ROM_VECTORS = {"2.0": 0x1FFFE945, "2.1": 0x1FFFE9A1, "2.2": 0x1FFFE9C1, "gd32": 0x1FFFF001}


def install_seed_check(emu):
    """At C V1.5D's reset (0x08013DF2, cpsid before AIRCR): what diag.S's
    seed (0x1519 = 0xA55B) left in RAM 0x20004C00-0x2000EFFF and BKP."""
    import struct as _st
    from unicorn import UC_HOOK_CODE

    def hit(uc, addr, size, _):
        ram = bytes(uc.mem_read(0x20004C00, 0xF000 - 0x4C00))
        ok = sum(1 for a in range(0x20004C00, 0x2000F000, 0x100)
                 if _st.unpack_from("<I", ram, a - 0x20004C00)[0] == 0x5EED0000 | (a >> 8) & 0xFFFF)
        bkp = [_st.unpack("<I", bytes(uc.mem_read(0x40006C04 + 4 * (k - 1) if k <= 10 else 0x40006C40 + 4 * (k - 11), 4)))[0] & 0xFFFF
               for k in range(1, 43)]
        okb = sum(1 for k, v in enumerate(bkp, 1) if v == 0xA500 | k)
        log.info("SEEDCHECK t=%d ms at C's reset: %d of %d RAM words, %d of 42 BKP_DR", emu_ms(), ok,
                 len(range(0x20004C00, 0x2000F000, 0x100)), okb)

    emu.uc.hook_add(UC_HOOK_CODE, hit, begin=0x08013DF2, end=0x08013DF2)


def install_boot_jump_log(emu):
    """Real Seplos bootloader: log the state it hands to the application at
    its jump (0x08000D04 `bx r0`, in 0x08000CC4): target, MSP, PRIMASK,
    SysTick, clocks. See src/platform/boot.rs reset_core_state."""
    import struct as _st
    import seplos_emu
    from unicorn import UC_HOOK_CODE
    from unicorn import arm_const as A

    def hit(uc, addr, size, _):
        r = lambda n: uc.reg_read(getattr(A, n))
        syst = _st.unpack("<I", bytes(uc.mem_read(0xE000E010, 4)))[0]
        sysclk, _, p1, p2 = seplos_emu.rcc_clocks(emu.rcc)
        log.info("BOOTJUMP t=%d ms -> 0x%08X msp=0x%08X primask=%d SysTick CSR=0x%X, SYSCLK %.0f MHz "
                 "(PCLK1 %.0f, PCLK2 %.0f), RCC CR=0x%08X CFGR=0x%08X CFGR2=0x%08X", emu_ms(), r("UC_ARM_REG_R0"),
                 r("UC_ARM_REG_MSP"), r("UC_ARM_REG_PRIMASK"), syst, sysclk / 1e6, p1 / 1e6, p2 / 1e6,
                 emu.rcc.regs.get(0, 0), emu.rcc.regs.get(4, 0), emu.rcc.regs.get(0x2C, 0))

    emu.uc.hook_add(UC_HOOK_CODE, hit, begin=0x08000D04, end=0x08000D04)

    def enter(uc, addr, size, _):
        if addr == 0x08000CC4:
            log.info("BOOTCHECK t=%d ms: start the app at 0x%08X (after TX idle, SP and marker checks)",
                     emu_ms(), r0(uc))
        elif addr == 0x08000CD6:
            log.info("BOOTCHECK t=%d ms: UART idle, checking SP and marker", emu_ms())
        else:
            sp, mk = _st.unpack("<II", bytes(uc.mem_read(0x08008000, 4)) + bytes(uc.mem_read(0x0803D000, 4)))
            log.warning("BOOTCHECK t=%d ms: app rejected (SP 0x%08X, marker 0x%08X): the bootloader parks", emu_ms(), sp, mk)

    r0 = lambda uc: uc.reg_read(A.UC_ARM_REG_R0)
    for a in (0x08000CC4, 0x08000CD6, 0x08000D06):
        emu.uc.hook_add(UC_HOOK_CODE, enter, begin=a, end=a)


def install_fake_rom(emu, ver):
    import struct as _st
    from unicorn import UC_HOOK_CODE
    from unicorn import arm_const as A
    from unicorn import UC_PROT_ALL
    emu.uc.mem_protect(0x1FFF0000, 0x10000, UC_PROT_ALL)  # executable, as the real ROM
    emu.uc.mem_write(0x1FFFB000, b"\xFE\xE7" * (0x4800 // 2))
    # Vectors 2..67 -> a "b ." at 0x1FFFE000, so a stray exception shows up
    # as ipsr != 0 at the first ROM fetch.
    emu.uc.mem_write(0x1FFFB000, _st.pack("<II", 0x20001000, ROM_VECTORS[ver]) + _st.pack("<I", 0x1FFFE001) * 66)
    log.info("fake ROM bootloader V%s at 0x1FFFB000 (reset vector 0x%08X)", ver, ROM_VECTORS[ver])

    def hit(uc, addr, size, _):
        r = lambda n: uc.reg_read(getattr(A, n))
        xpsr = r("UC_ARM_REG_XPSR")
        log.info("ROMJUMP t=%d ms pc=0x%08X msp=0x%08X ipsr=%d primask=%d control=%d",
                 emu_ms(), addr, r("UC_ARM_REG_MSP"), xpsr & 0x1FF, r("UC_ARM_REG_PRIMASK"), r("UC_ARM_REG_CONTROL"))
        for port, pins in (("A", (10, 11)), ("B", (11,)), ("D", (0,)), ("E", (12, 13))):
            g = emu.gpio[port].regs
            cr = g.get(0, 0) | (g.get(4, 0) << 32)
            odr = g.get(0xC, 0)
            log.info("ROMJUMP GPIO%s %s", port, " ".join(
                f"P{port}{p}:mode{(cr >> 4 * p) & 3}/cnf{(cr >> 4 * p + 2) & 3}/odr{odr >> p & 1}" for p in pins))
        rcc = emu.rcc.regs if hasattr(emu, "rcc") else {}
        log.info("ROMJUMP RCC CR=0x%08X CFGR=0x%08X CFGR2=0x%08X", rcc.get(0, 0), rcc.get(4, 0), rcc.get(0x2C, 0))
        sys.stderr.flush()
        os._exit(0)

    emu.uc.hook_add(UC_HOOK_CODE, hit, begin=0x1FFFB000, end=0x1FFFF7FF)


def main():
    argv = sys.argv[1:]
    if "--dump-gpio" in argv:
        i = argv.index("--dump-gpio")
        GPIO_DUMP["at"] = sorted(int(x) for x in argv[i + 1].split(","))
        del argv[i:i + 2]
    GPIO_DUMP["is_c"] = any(a.endswith(".hex") for a in argv)
    if "--scen-at" in argv:
        i = argv.index("--scen-at")
        GPIO_DUMP["scen"] = (int(argv[i + 1]), argv[i + 2])
        del argv[i:i + 3]
    if "--short-at" in argv:
        i = argv.index("--short-at")
        GPIO_DUMP["short"] = [int(argv[i + 1]), int(argv[i + 2]), None]
        del argv[i:i + 3]
    if "--poke-cfg" in argv:
        i = argv.index("--poke-cfg")
        GPIO_DUMP["poke"] = (int(argv[i + 1], 0), int(argv[i + 2], 0), int(argv[i + 3]))
        del argv[i:i + 4]
    if "--peek" in argv:
        i = argv.index("--peek")
        GPIO_DUMP["peek"] = (int(argv[i + 1]), int(argv[i + 2], 0), int(argv[i + 3]))
        del argv[i:i + 4]
    if "--seplos-bootloader" in argv:
        REAL_BOOT["on"] = True  # stays in argv for seplos_emu
    if "--host-baud" in argv:
        i = argv.index("--host-baud")
        HOST_BAUD["rate"] = int(argv[i + 1])
        del argv[i:i + 2]
    if "--seed-check" in argv:
        argv.remove("--seed-check")
        GPIO_DUMP["seed_check"] = True
    if "--fake-rom" in argv:
        i = argv.index("--fake-rom")
        GPIO_DUMP["fake_rom"] = argv[i + 1]
        del argv[i:i + 2]
    if "--cells" in argv:
        argv.remove("--cells")
        GPIO_DUMP["cells"] = True
    if "--afe-cut" in argv:
        i = argv.index("--afe-cut")
        GPIO_DUMP["afe_cut"] = int(argv[i + 1])
        del argv[i:i + 2]
    if "--watch-gpio" in argv:
        argv.remove("--watch-gpio")
        GPIO_DUMP["watch"] = True
    if "--clock-file" in argv:
        i = argv.index("--clock-file")
        CLOCK["path"] = argv[i + 1]
        del argv[i:i + 2]
    can_target = None
    if "--can" in argv:
        i = argv.index("--can")
        can_target = argv[i + 1]
        del argv[i:i + 2]
    target = None
    if "--bridge" in argv:
        i = argv.index("--bridge")
        target = argv[i + 1]
        del argv[i:i + 2]
    uart = None
    if "--uart" in argv:
        i = argv.index("--uart")
        uart = argv[i + 1].lower()
        del argv[i:i + 2]
    if uart is None:
        fw = next((a for a in argv if not a.startswith("-")), "")
        uart = "uart4"
    if uart not in UART_BASES:
        sys.exit(f"--uart must be one of {', '.join(UART_BASES)}")
    target = target or os.environ.get("SEPLOS_BRIDGE", "127.0.0.1:9600")
    host, _, port = target.rpartition(":")

    h = logging.StreamHandler(sys.stderr)
    h.setFormatter(logging.Formatter("[bridge] %(message)s"))
    log.addHandler(h)
    log.setLevel(logging.INFO)
    log.propagate = False

    # seplos_emu.py: in the working directory (emulator/, as documented),
    # else the emulator directory above this one.
    sys.path.insert(0, os.getcwd() if os.path.exists("seplos_emu.py")
                    else os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import seplos_emu

    boot_out = os.path.abspath(os.environ.get("SEPLOS_BOOT_OUT", "updated.hex"))
    if "--boot-out" in argv:
        i = argv.index("--boot-out")
        boot_out = os.path.abspath(argv[i + 1])
        del argv[i:i + 2]
    fw = next((a for a in argv if not a.startswith("-")), None)
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)

    def on_update(boot):
        import bootloader_emu
        n = bootloader_emu.write_hex(boot_out, boot.image)
        log.info("== update done: %d bytes -> %s; restarting into it ==", n, boot_out)
        time.sleep(0.5)  # let the WFG reply leave
        new_argv = [a if a != fw else boot_out for a in argv]
        extra = ["--bridge", target, "--uart", "uart4", "--boot-out", boot_out]
        if can_target:
            extra += ["--can", can_target]
        os.execv(sys.executable, [sys.executable, os.path.abspath(__file__)] + new_argv + extra)

    def factory(*a, **kw):
        EMU["uc"] = kw.get("uc", a[2] if len(a) >= 3 else None)
        return TcpSerialLink(*a, host=host, port=int(port), uart=uart,
                             firmware=fw and os.path.abspath(fw), on_update=on_update, **kw)

    seplos_emu.ModbusDisplayLink = factory

    # Flash page erases happen in the emulator's flash controller
    # (FlashInterface): log them, and note the marker page.
    def on_erase(page):
        log.info("flash page 0x%08X erased by the firmware", page)
        if page == 0x0803D000:
            MARKER_ERASED["t"] = time.monotonic()

    # (The independent watchdog is modelled in seplos_emu itself: it resets
    # the emulator, which re-executes this process like SYSRESETREQ.)
    orig_init = seplos_emu.SeplosEmulator.__init__

    def emu_init(self, *a, **kw):
        orig_init(self, *a, **kw)
        EMU["emu"] = self
        self.flash_if.on_erase.append(on_erase)
        if GPIO_DUMP.get("fake_rom"):
            install_fake_rom(self, GPIO_DUMP["fake_rom"])
        if GPIO_DUMP.get("seed_check"):
            install_seed_check(self)
        if REAL_BOOT["on"]:
            install_boot_jump_log(self)
        try:
            from unicorn import UC_HOOK_MEM_WRITE
            self.uc.hook_add(UC_HOOK_MEM_WRITE, usart3_dr_write, begin=0x40004804, end=0x40004804)
        except Exception as e:  # noqa: BLE001
            log.warning("USART3 log hook not installed: %s", e)

    seplos_emu.SeplosEmulator.__init__ = emu_init

    # Log AFE balance-register writes (0x41/0x42): [reg, data, crc].
    afe_w = seplos_emu.I2CAFE.i2c_write
    afe_start = seplos_emu.I2CAFE.i2c_start

    def afe_i2c_start(self, is_read):
        if not is_read:
            self._wbytes = []
        return afe_start(self, is_read)

    def afe_i2c_write(self, byte):
        getattr(self, "_wbytes", []).append(byte)
        b = getattr(self, "_wbytes", [])
        if len(b) == 3 and b[0] in (0x41, 0x42):
            log.info("AFEW t=%d ms reg=0x%02X data=0x%02X", emu_ms(), b[0], b[1])
        return afe_w(self, byte)

    seplos_emu.I2CAFE.i2c_start = afe_i2c_start

    # Log USART3 (BLE) output line by line.
    usart_w = seplos_emu.USART.write
    ble_line = bytearray()

    def usart_write(self, offset, size, value):
        if self.name == "USART3" and (offset & ~3) == 0x04:
            ble_line.append(value & 0xFF)
            if value & 0xFF == 0x0A or len(ble_line) > 80:
                log.info("BLETX t=%d ms %r", emu_ms(), bytes(ble_line))
                ble_line.clear()
        return usart_w(self, offset, size, value)

    seplos_emu.USART.write = usart_write
    seplos_emu.I2CAFE.i2c_write = afe_i2c_write
    if can_target:
        ch, _, cp = can_target.rpartition(":")
        link = CanTcp(ch, int(cp))
        CAN_LINK["link"] = link
        orig = seplos_emu.CAN._log_tx

        def _log_tx(self, tir_offset):
            orig(self, tir_offset)
            if self.name == "CAN2" and self.tx_log:
                f = self.mb[(tir_offset - 0x180) >> 4].frame()
                link.send(f.line())

        seplos_emu.CAN._log_tx = _log_tx
    sys.argv = [sys.argv[0]] + argv
    seplos_emu.main()


if __name__ == "__main__":
    main()
