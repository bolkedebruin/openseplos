#!/usr/bin/env python3
"""Firmware update over the BMS bootloader protocol (the one UpdateBMS.exe
speaks: decompiled BootLoader/MainWindow.xaml.cs DownLoad_Click), for a
real pack over RS485 or the emulator over TCP.

Emulator (TCP): it listens; start the emulator bridge (emu_bridge.py)
with --bridge 127.0.0.1:<port>:

    python3 fwupdate.py firmware.ehex [--port 9600] [--verify] [--readback]

Real BMS (serial, stdlib only, e.g. a USB-RS485 adapter on
RS485-1; stop batlog first, it polls the same port):

    python3 fwupdate.py --serial /dev/ttyUSB0 --probe
    python3 fwupdate.py firmware.ehex --serial /dev/ttyUSB0 --enter-bootloader [--verify]

--probe             send one RFL and report whether a bootloader answers
                    (with --single-pack only, see below).
--enter-bootloader  required to send Modbus 0x1519 on a serial port. This
                    STOPS THE BMS (no protection, FETs off) until a firmware
                    is written and started. Without it, the update only
                    proceeds if a bootloader already answers RFL.
--baud N            serial speed (UpdateBMS default 19200): the bootloader's
--app-baud N        the application's Modbus speed, if not --baud (e.g. 115200):
                    0x1519, --reset-first, --verify and --watch-boot's Modbus
                    reads go at N, the bootloader frames at --baud (the Seplos
                    bootloader listens at 19200 only). On a serial port the
                    speed is switched once the bytes before have gone out.
                    The emulator bridge's TCP link runs at one baud for the
                    whole run (emu_bridge --host-baud, 19200 by default):
                    for a session at two bauds use the hub's updater node
                    (pc_nodes.py, can_scenario --pc updater:app_baud=N),
                    which runs session() on bus time
--readback          after the update, read the flash back with RFD (our own
                    command, emulated bootloader only) and compare
--verify            after the restart, read Modbus 0x1700 (product identity)
--addr N            the pack's Modbus address for 0x1519, --reset-first, --verify
                    and --watch-boot (default 0; an OpenSeplos pack in bank mode
                    answers only its bank address, 1-16, never 0)
--quiet-bank        before 0x1519, a broadcast FC10 0x1518 = 0x0000 to address 0
                    (no answer, no reset): OpenSeplos packs in bank mode keep
                    their bank frames off the bus while an update runs (20 s
                    after the last update frame, bank-modbus's bus watch)
--single-pack       the bus has this one pack (a PC cable on a lone pack):
                    allows --probe, --catch, --watch-boot and the probe for
                    a pack already in the bootloader, and RFL beyond the
                    window below. On a shared bus (packs chained on their
                    internal ports) these are refused: the boot window
                    (tools/seplos_bl, the real pack's bootloader)
                    stays in download mode on any valid RFL, whatever its
                    address, so a pack that restarts while RFLs go out
                    (a crash, its watchdog, power) is caught too and erases
                    its application.
--rfl-window S      RFL only within S seconds after the 0x1519 echo (default
                    2), and none once the bootloader has answered
--catch S           for S seconds from the start, send RFL every ~0.2 s and
                    update without 0x1519 once the bootloader answers: with the
                    boot-window bootloader (tools/seplos_bl) this
                    replaces a firmware that crashes at boot -- power-cycle
                    the BMS while this runs.
--reset-first       with --catch: first reset the BMS remotely (Modbus 0x1519 =
                    0xB002, the diagnostic C build with the boot-window
                    installer, tools/c_rombl) instead of a power
                    cycle; a software reset runs through the bootloader too.
--watch-boot S      after WFG, for S seconds alternate RFL and Modbus 0x1000
                    reads and log who answers when: does the bootloader
                    listen for a while after a reset before the app starts?
--log FILE          log every byte sent and received, with timestamps
"""
import os
import select
import socket
import sys
import threading
import time

sys.path.insert(0, __import__("os").path.dirname(__file__))
from bootloader_emu import FLASH_BASE, build, checksum, parse_hex  # noqa: E402

ENTER_BOOT = bytes([0, 16, 21, 25, 0, 1, 2, 85, 170, 82, 39])
ENTER_BOOT_ACK = bytes([0, 16, 21, 25, 0, 1, 213, 211])
# AppDataFrame(VER 0x26, CID2 0x45, INFO 01 06 00) as UpdateBMS sends it.
ASCII_RESTART = b"~260046450006010600FD25\r"


class _Clock(threading.local):
    """time(), sleep() and say(): the wall clock and stdout, or in a PC node
    of the hub (pc_nodes.SimLink, its own thread) that node's bus time and
    log: the update's code runs unchanged in both."""
    src = None

    def time(self):
        return (self.src or time).time()

    def sleep(self, s):
        (self.src or time).sleep(s)

    def say(self, *msg):
        if self.src is not None:
            self.src.say(*msg)
        else:
            print(*msg, flush=True)


clock = _Clock()
say = clock.say


def drain(s):
    """Drop what the link has received so far (stale bytes from other
    traffic on a shared bus), before a request whose answer is awaited."""
    f = getattr(s, "flush_input", None) or getattr(s, "reset_input", None)
    if f is not None:
        f()


def set_baud(s, baud):
    """The link's speed for what follows (a link without a baud ignores it)."""
    f = getattr(s, "set_baud", None)
    if f is not None and baud:
        f(baud)


def quiet_bank_frame():
    """FC10 0x1518 = 0x0000 to the broadcast address 0: a no-op for every
    pack, but OpenSeplos's bank sees an update starting and keeps quiet."""
    q = bytes([0, 16, 0x15, 0x18, 0, 1, 2, 0, 0])
    return q + modbus_crc(q)


def modbus_enter_boot(addr=0):
    """Modbus FC10 0x1519 = 0x55AA to `addr` and the echo it gets: ENTER_BOOT
    and ENTER_BOOT_ACK for address 0."""
    q = bytes([addr, 16, 21, 25, 0, 1, 2, 85, 170])
    q += modbus_crc(q)
    return q, q[:6] + modbus_crc(q[:6])


class SerialLink:
    """Raw 8N1 serial port via termios (no pyserial needed)."""

    def __init__(self, dev, baud):
        import termios
        speeds = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
                  57600: termios.B57600, 115200: termios.B115200}
        self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = 0
        a[1] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] = 0
        a[4] = a[5] = speeds[baud]
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.speeds, self.baud = speeds, baud

    def set_baud(self, baud):
        """After what was written has gone out (TCSADRAIN)."""
        import termios
        if baud == self.baud:
            return
        a = termios.tcgetattr(self.fd)
        a[4] = a[5] = self.speeds[baud]
        termios.tcsetattr(self.fd, termios.TCSADRAIN, a)
        self.baud = baud

    def sendall(self, b):
        while b:
            select.select([], [self.fd], [], 1.0)
            n = os.write(self.fd, b)
            b = b[n:]

    def recv(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        return os.read(self.fd, 4096) if r else None

    def flush_input(self):
        import termios
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self):
        os.close(self.fd)


class LoggedLink:
    """Wraps a link and logs every byte with a timestamp."""

    def __init__(self, link, path):
        self.link, self.f, self.t0 = link, open(path, "a", buffering=1), clock.time()
        self.f.write(f"# start {time.strftime('%Y-%m-%d %H:%M:%S')}\n")

    def note(self, msg):
        self.f.write(f"{clock.time() - self.t0:10.3f} -- {msg}\n")

    def sendall(self, b):
        self.f.write(f"{clock.time() - self.t0:10.3f} TX {b.hex()}\n")
        self.link.sendall(b)

    def recv(self, timeout):
        d = self.link.recv(timeout)
        if d:
            self.f.write(f"{clock.time() - self.t0:10.3f} RX {d.hex()}\n")
        return d

    def set_baud(self, baud):
        if getattr(self.link, "baud", baud) != baud:
            self.note(f"baud {baud}")
        set_baud(self.link, baud)

    def flush_input(self):
        drain(self.link)

    def close(self):
        self.link.close()


class TcpLink:
    """The emulator bridge's connection. The emulator re-executes on a
    system reset (the firmware's reset after 0x1519, and the Python
    bootloader model after WFG), and the bridge then connects again: take
    the newest connection whenever one is waiting, and wait for one when
    the current one closes."""

    def __init__(self, sock, srv=None):
        self.s, self.srv = sock, srv

    def _reconnect(self, wait):
        if self.srv is None:
            return False
        r, _, _ = select.select([self.srv], [], [], wait)
        if not r:
            return False
        try:
            self.s.close()
        except OSError:
            pass
        self.s = self.srv.accept()[0]
        say("bridge reconnected (emulator reset)")
        return True

    def sendall(self, b):
        self._reconnect(0)
        try:
            self.s.sendall(b)
        except OSError:
            if not self._reconnect(15):
                raise
            self.s.sendall(b)

    def recv(self, timeout):
        self._reconnect(0)
        self.s.settimeout(timeout)
        try:
            d = self.s.recv(4096)
            if not d:
                if self._reconnect(15):
                    return None
                raise EOFError
            return d
        except socket.timeout:
            return None
        except OSError:
            if self._reconnect(15):
                return None
            raise

    def flush_input(self):
        self.s.setblocking(False)
        try:
            while self.s.recv(4096):
                pass
        except (BlockingIOError, OSError):
            pass
        finally:
            self.s.setblocking(True)

    def close(self):
        self.s.close()


def recv_until(s, pred, timeout):
    buf, t0 = b"", clock.time()
    while clock.time() - t0 < timeout:
        try:
            d = s.recv(0.2)
        except EOFError:
            break
        if d:
            buf += d
            if pred(buf):
                return buf
    return buf


class Garbled(RuntimeError):
    """A bootloader reply whose checksum or end does not match: on a shared
    bus, two bootloaders answering at once (another pack caught in its boot
    window) look like this."""


def boot_cmd(s, cid, data=b"", adr=0, timeout=3.0):
    drain(s)
    s.sendall(build(cid[0], cid[1], cid[2], data, adr))
    # Complete by length, not by the trailing CRs: read-back data may hold
    # 0x0D 0x0D 0x0D 0x0D itself.
    r = recv_until(s, lambda b: len(b) >= 17 and len(b) >= 17 + int.from_bytes(b[7:9], "big"), timeout)
    if not r.startswith(b"::::"):
        raise RuntimeError(f"{cid}: no reply ({r[:40]!r})")
    n = int.from_bytes(r[7:9], "big")
    if int.from_bytes(r[11 + n:13 + n], "big") != checksum(r[4:11 + n]) or r[13 + n:17 + n] != b"\r\r\r\r":
        raise Garbled(f"{cid}: garbled reply ({r[:24].hex()}...)")
    return chr(r[6]), r[11:11 + n]


def packets(path, size):
    """UpdateBMS packing: data bytes in file order, address of each packet's
    first byte; ADR = (addr & 0xFFFFF) >> 4."""
    mem = parse_hex(path)
    addrs = sorted(mem)
    out, cur, start = [], bytearray(), None
    prev = None
    for a in addrs:
        if prev is not None and a != prev + 1 and cur:
            out.append((start, bytes(cur)))  # gap: UpdateBMS would not notice
            cur, start = bytearray(), None
        if start is None:
            start = a
        cur.append(mem[a])
        prev = a
        if len(cur) == size:
            out.append((start, bytes(cur)))
            cur, start = bytearray(), None
    if cur:
        out.append((start, bytes(cur)))
    # The bootloader writes a packet at ADR x 16: one that does not start
    # on 16 bytes would land up to 15 bytes too low. Images from
    # tools/mkimage.py have no gaps; a raw objcopy -O ihex of an
    # ELF can (between sections).
    bad = [a for a, _ in out if a % 16]
    if bad:
        sys.exit(f"{path}: packet at 0x{bad[0]:08X} not 16-byte aligned (a gap in the hex file); "
                 "make the image with tools/mkimage.py")
    return out, mem


def modbus_crc(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return bytes([c & 0xFF, c >> 8])


RFL_WINDOW_S = 2.0      # RFL only this long after the 0x1519 echo (shared bus)
WFD_TRIES = 3           # a data packet's tries (garbled, missing or 'N' answers)
WFD_PAUSE_S = 1.5       # between them: longer than another pack's 1 s boot window
SHARED_BUS_HAZARD = (
    "refused without --single-pack: on a shared bus the boot window of every other pack "
    "that restarts now (a crash, its watchdog, power) stays in download mode on this RFL too "
    "and erases its application (tools/seplos_bl)")


def arg(name, default=None):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def probe(s):
    try:
        c, d = boot_cmd(s, "RFL", timeout=1.0)
        say(f"bootloader answers: RFL -> {c}, packet size {int.from_bytes(d, 'big')}")
        return True
    except RuntimeError as e:
        say(f"no bootloader answer ({e})")
        return False


def main():
    serial_dev = arg("--serial")
    single = "--single-pack" in sys.argv
    for opt in ("--probe", "--catch", "--watch-boot"):
        if opt in sys.argv and not single:
            sys.exit(f"{opt}: {SHARED_BUS_HAZARD}")
    boot_baud = int(arg("--baud", "19200"))
    app_baud = int(arg("--app-baud", str(boot_baud)))
    addr = int(arg("--addr", "0"), 0)
    opts = dict(app_baud=app_baud, boot_baud=boot_baud, addr=addr, quiet="--quiet-bank" in sys.argv,
                rfl_window=None if single else float(arg("--rfl-window", str(RFL_WINDOW_S))),
                readback="--readback" in sys.argv,
                verify="--verify" in sys.argv,
                watch=float(arg("--watch-boot")) if arg("--watch-boot") else None)
    if serial_dev:
        s = SerialLink(serial_dev, boot_baud)
        if arg("--log"):
            s = LoggedLink(s, arg("--log"))
        say(f"serial {serial_dev} @ {boot_baud}" + (f", application @ {app_baud}" if app_baud != boot_baud else ""))
        if "--probe" in sys.argv:
            sys.exit(0 if probe(s) else 1)
        path = sys.argv[1]
        srv = None
        if arg("--catch"):
            if "--reset-first" in sys.argv:
                set_baud(s, app_baud)
                reset_first(s, addr)
            else:
                say(f"catching the boot window for {arg('--catch')} s: power-cycle the BMS now")
            set_baud(s, boot_baud)
            if not catch_boot(s, float(arg("--catch"))):
                sys.exit("no bootloader answer in time")
            enter = False
        elif single and probe(s):
            say("already in the bootloader: not sending 0x1519")
            enter = False
        elif "--enter-bootloader" not in sys.argv:
            sys.exit(("no bootloader answer; " if single else "")
                     + "--enter-bootloader is needed to send 0x1519 "
                     "(this stops the BMS until the update is complete)")
        else:
            enter = True
    else:
        path = sys.argv[1]
        port = int(arg("--port", "9600"))
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", port))
        srv.listen(1)
        if app_baud != boot_baud:
            say(f"--app-baud {app_baud}: the bridge's TCP link has one baud (emu_bridge --host-baud), "
                "this changes nothing on it; can_scenario --pc updater:app_baud=N runs both")
        say(f"waiting for the emulator bridge on 127.0.0.1:{port} ...")
        s = TcpLink(srv.accept()[0], srv)
        if arg("--catch"):
            say("bridge connected; catching the boot window")
            if "--reset-first" in sys.argv:
                clock.sleep(20)  # let the firmware boot
                reset_first(s, addr)
            if not catch_boot(s, float(arg("--catch"))):
                sys.exit("no bootloader answer in time")
            enter = False
        else:
            say("bridge connected; letting the firmware boot")
            clock.sleep(20)
            enter = True
    session(s, path, enter=enter, srv=srv, **opts)


def session(s, path, enter=True, app_baud=19200, boot_baud=19200, addr=0, verify=False,
            readback=False, watch=None, srv=None, phases=None, quiet=False, rfl_window=None):
    """The update from the decision to send 0x1519 on: 0x1519 at the
    application's baud (`enter`), the bootloader at boot_baud, then
    --verify's 0x1700 at the application's baud. `phases` gets
    [time, what] marks (pc_nodes' report)."""
    pk, _ = packets(path, 512)  # parse the file before touching the BMS
    say(f"{path}: {len(pk)} packets of up to 512 bytes")
    if enter:
        set_baud(s, app_baud)
        if quiet:
            s.sendall(quiet_bank_frame())
            mark(phases, "bank quiet (0x1518 = 0 to address 0)")
            say("-> 0x1518 = 0x0000 to address 0 (the bank keeps quiet)")
            clock.sleep(0.1)
        echo_at = enter_bootloader(s, addr, phases)
    set_baud(s, boot_baud)
    rfl_until = echo_at + rfl_window if enter and rfl_window is not None else None
    return run_update(s, path, srv, readback=readback, verify=verify, watch=watch, addr=addr,
                      app_baud=app_baud, boot_baud=boot_baud, phases=phases, rfl_until=rfl_until)


def mark(phases, what):
    if phases is not None:
        phases.append([round(clock.time(), 3), what])


RESET_BMS = bytes([0, 16, 21, 25, 0, 1, 2, 0xB0, 0x02])
# 0x1518 = 0x55AA "System Reset": stock C (0x08012800) and the Rust firmware.
SYSTEM_RESET = bytes([0, 16, 21, 24, 0, 1, 2, 0x55, 0xAA])


def reset_first(s, addr=0):
    """A remote reset with its echo: 0x1519 = 0xB002 (C's own reset in the
    diagnostic build), else 0x1518 = 0x55AA (stock C, Rust; the Rust
    firmware answers 0xB002 with an exception)."""
    for cmd, name in ((RESET_BMS, "0x1519 = 0xB002"), (SYSTEM_RESET, "0x1518 = 0x55AA")):
        q = bytes([addr]) + cmd[1:] + modbus_crc(bytes([addr]) + cmd[1:])
        for _ in range(3):
            s.sendall(q)
            r = recv_until(s, lambda b: len(b) >= 8, 3)
            if r[:6] == q[:6]:
                say(f"-> {name}: the BMS resets")
                return
    sys.exit("no echo to 0x1519 = 0xB002 nor to 0x1518 = 0x55AA")


def catch_boot(s, secs):
    """RFL until the bootloader answers (its boot window) or secs pass."""
    rfl = build("R", "F", "L")
    t0 = clock.time()
    while clock.time() - t0 < secs:
        s.sendall(rfl)
        r = recv_until(s, lambda b: len(b) >= 17 and b.startswith(b"::::"), 0.2)
        if r.startswith(b"::::"):
            say(f"caught the bootloader after {clock.time() - t0:.1f} s")
            return True
    return False


def enter_bootloader(s, addr=0, phases=None):
    q, ack = modbus_enter_boot(addr)
    say(f"-> 0x1519 = 0x55AA (enter bootloader)" + (f" to address {addr}" if addr else ""))
    for attempt in range(5):
        mark(phases, f"0x1519 sent (attempt {attempt + 1})")
        drain(s)
        s.sendall(q)
        r = recv_until(s, lambda b: len(b) >= 8, 15)
        if r[:8] == ack:
            break
        say(f"   attempt {attempt + 1}: {r.hex() or 'no reply'}")
    else:
        sys.exit("firmware did not acknowledge 0x1519")
    echo_at = clock.time()
    mark(phases, "0x1519 echo")
    say("<- echo OK")
    s.sendall(ASCII_RESTART)
    clock.sleep(1)
    return echo_at


def watch_boot(s, secs, t0, addr=0, app_baud=19200, boot_baud=19200):
    """After WFG: alternate RFL and Modbus 0x1000 and log who answers."""
    q = bytes([addr, 4, 0x10, 0, 0, 0x12])
    q += modbus_crc(q)
    rfl = build("R", "F", "L")
    boot, app, k = [], [], 0
    while clock.time() - t0 < secs:
        k += 1
        if k % 2:
            set_baud(s, boot_baud)
            s.sendall(rfl)
            r = recv_until(s, lambda b: len(b) >= 17 and b.startswith(b"::::"), 0.15)
            if r.startswith(b"::::"):
                boot.append(clock.time() - t0)
        else:
            set_baud(s, app_baud)
            s.sendall(q)
            r = recv_until(s, lambda b: len(b) >= 41, 0.25)
            if len(r) >= 41 and r[:3] == bytes([addr, 4, 0x24]):
                app.append(clock.time() - t0)
        if hasattr(s, "note") and r:
            s.note(f"{'RFL' if k % 2 else 'MB'} answered at +{clock.time() - t0:.3f} s")
    fmt = lambda v: f"{len(v)} answers, first +{v[0]:.2f} s, last +{v[-1]:.2f} s" if v else "no answer"
    say(f"after WFG ({secs:.0f} s): bootloader RFL {fmt(boot)}; application Modbus {fmt(app)}")


def run_update(s, path, srv, readback=False, verify=False, watch=None, addr=0, app_baud=19200,
               boot_baud=19200, phases=None, rfl_until=None):
    # Like UpdateBMS: keep asking for the packet size until the bootloader
    # answers (the firmware first saves its EEPROM and erases the marker);
    # on a shared bus only until rfl_until (the boot window hazard, see
    # --single-pack), and never again once it has answered.
    t0 = clock.time()
    garbled = 0
    while True:
        if rfl_until is not None and clock.time() >= rfl_until:
            mark(phases, "no clean RFL answer in the window")
            if garbled:
                sys.exit(f"{garbled} garbled RFL answers: more than one bootloader is answering (another "
                         "pack caught in its boot window?). Not erasing (no WFE): that pack's download "
                         "mode ends with its 60 s idle timeout and its application is intact; retry then")
            sys.exit("the bootloader did not answer RFL within the window after the 0x1519 echo; "
                     "no more RFL (another pack restarting now would be caught in its boot "
                     "window): --rfl-window S, or --single-pack on a lone pack")
        try:
            c, d = boot_cmd(s, "RFL", timeout=0.3)  # poll fast: time the entry
            break
        except Garbled:
            garbled += 1
        except RuntimeError:
            if clock.time() - t0 > 90:
                sys.exit("bootloader did not answer RFL (marker not erased?)")
    mark(phases, "RFL answered")
    say(f"bootloader answered after {clock.time() - t0:.1f} s")
    size = int.from_bytes(d, "big")
    say(f"RFL -> {c}, packet size {size}")
    try:
        c, _ = boot_cmd(s, "WFE")
    except RuntimeError as e:
        mark(phases, f"WFE: {e}")
        sys.exit(f"WFE: {e}")
    mark(phases, f"WFE -> {c}")
    say(f"WFE -> {c}")
    pk, mem = packets(path, size)
    t0 = clock.time()
    retried = 0
    for k, (addr_k, data) in enumerate(pk, 1):
        # A garbled, missing or 'N' answer is retried after WFD_PAUSE_S: on a
        # shared bus another pack's bootloader answers our frames with errors
        # while its boot window lasts (1 s after it restarts), and the
        # bootloader takes the same packet twice (UpdateBMS's packing does).
        for attempt in range(WFD_TRIES):
            try:
                c, _ = boot_cmd(s, "WFD", data, (addr_k & 0xFFFFF) >> 4)
                err = None if c == "B" else f"-> {c}"
            except RuntimeError as e:
                err = str(e)
            if err is None:
                break
            retried += 1
            mark(phases, f"WFD #{k}: {err} (try {attempt + 1})")
            say(f"WFD #{k} at 0x{addr_k:08X}: {err}" + (", again" if attempt + 1 < WFD_TRIES else ""))
            clock.sleep(WFD_PAUSE_S)
        else:
            sys.exit(f"WFD #{k} at 0x{addr_k:08X}: {err} ({WFD_TRIES} tries)")
    mark(phases, f"WFD x {len(pk)} OK" + (f" ({retried} retried)" if retried else ""))
    say(f"WFD x {len(pk)} ({sum(len(d) for _, d in pk)} bytes) OK in {clock.time() - t0:.1f} s")

    if readback:
        bad = 0
        for addr_k, data in pk:
            c, back = boot_cmd(s, "RFD", len(data).to_bytes(2, "big"), (addr_k & 0xFFFFF) >> 4)
            bad += back != data
        say(f"RFD read-back: {len(pk) - bad}/{len(pk)} packets identical")

    c, _ = boot_cmd(s, "WFG")
    t_wfg = clock.time()
    mark(phases, f"WFG -> {c}")
    say(f"WFG -> {c}: update complete, the BMS restarts")
    if watch:
        watch_boot(s, watch, t_wfg, addr=addr, app_baud=app_baud, boot_baud=boot_baud)

    if verify:
        if srv is not None and s._reconnect(5):
            say("bridge reconnected (new firmware); waiting for boot")
        else:
            say("waiting for the new firmware to boot")
        clock.sleep(25)
        set_baud(s, app_baud)
        q = bytes([addr, 4, 0x17, 0, 0, 0x33])
        for _ in range(5):
            s.sendall(q + modbus_crc(q))
            r = recv_until(s, lambda b: len(b) >= 5 + 0x66, 15)
            if len(r) >= 5 + 0x66:
                ident = r[3:3 + 0x66]
                mark(phases, "verify: 0x1700 answered")
                say("0x1700 identity:", ident.replace(b"\0", b" ").decode("ascii", "replace").strip())
                say("   raw:", ident.hex())
                break
            say("   no 0x1700 reply yet")
        else:
            mark(phases, "verify: no 0x1700 answer")
            return False
    return True


if __name__ == "__main__":
    main()
