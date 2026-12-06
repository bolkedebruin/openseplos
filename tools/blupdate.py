#!/usr/bin/env python3
"""The Rust bootloader's inactive slot, written by the running OpenSeplos
firmware over Modbus (FC04 / FC10 0xB000, src/platform/bl_update/).

    blupdate.py --serial /dev/ttyUSB0 status               # the channel, both slots
    blupdate.py --serial /dev/ttyUSB0 send IMG_A IMG_B     # send, commit, wait, verify
    blupdate.py --serial /dev/ttyUSB0 send IMG             # one image (for the target slot)
    blupdate.py --serial /dev/ttyUSB0 send --allow-older IMG_A IMG_B
                                                           # a version older than the running
                                                           # slot's (refused otherwise)
    blupdate.py --serial /dev/ttyUSB0 abort                # end a session (not while writing)
    blupdate.py --serial /dev/ttyUSB0 install STAGE0       # the one-time stage-0 install
                                                           # (a build with --features stage0-install)
    blupdate.py --tcp 9900 ...                             # the emulator's UART4 bridge
                                                           # (emu_bridge --bridge 127.0.0.1:9900)

Images: the slot files tools/osbl/osbl.py build makes (slot_a.bin,
slot_b.bin: the bootloader linked at its slot's base, the slot header at
0x40, a 32-byte trailer). Give both: the tool sends the one for the slot
stage 0 does not start (0xB00B). Refused while the slot stage 0 starts has
not confirmed a start (a new bootloader that has not run yet).

What it does: refuses to start while the pack's preconditions fail
(0xB011: they are listed), unlock, announce the size and CRC32, the
chunks in order (a lost reply: the same chunk again, which the firmware
takes once; after an error it resumes from the firmware's count), checks
that the image is staged, commits, polls the write's progress, then reads
back the slot and its commit record through the flash window (0xC000) and
checks stage 0's choice as stage 0 makes it. Every refusal
prints the firmware's reason (0xB002).

Link: --baud 115200 for UART4 at 115200 (19200 by default); --addr N for
a pack in a bank (1-16); --chunk N data bytes per chunk (at most 240;
smaller for BLE). Stdlib only (termios). Stop batlog first for a serial
port it holds.

`session(link, images)` is the whole update on any link with sendall,
read(n, timeout), reset_input, sleep, time, say: the emulator's RS485 hub
runs it as a PC tool (emulator/bridge/pc_nodes.py).
"""
import os
import random
import socket
import struct
import sys
import time
import zlib

# ------------------------------------------------------------ the format ---
# The `bootimage` crate's formats (the Rust crate is the reference;
# tools/osbl/osbl.py builds the files): a slot file is the image (linked at
# its slot's base, the slot header at 0x40) and a 32-byte trailer; the
# slot's record page starts with the commit record, then the trial and
# confirm marks.

PAGE = 2048
REGION = 0x08002000
SLOT_SIZE = 5 * PAGE
SLOT_BASE = {0: 0x08002000, 1: 0x08004800}
SLOT_RECORD = {0: 0x08007000, 1: 0x08007800}
HEADER_OFFSET, HEADER_MAGIC = 0x40, int.from_bytes(b"OSBH", "little")
COMMIT_MAGIC = int.from_bytes(b"OSBC", "little")
TRAILER_MAGIC = int.from_bytes(b"OSTR", "little")
TRAILER_LEN = 32
BOARD_ID = 0x04184820
REC_TRIAL, REC_CONFIRM, CONFIRM_MARK = 0x20, 0x22, 0xC0F1
NAMES = {0: "A", 1: "B"}
FAULTS = ["no commit record", "record for the other slot", "CRC", "header", "vectors", "failed its trial"]


def crc32(b):
    return zlib.crc32(b) & 0xFFFFFFFF


def parse_trailer(b):
    """The trailer at the end of `b`: {kind, len, crc, board, flags, base} or None."""
    if len(b) < TRAILER_LEN:
        return None
    t = b[-TRAILER_LEN:]
    magic, fmt, kind, z, ln, c, board, flags, base, tc = struct.unpack("<IHBBIIIIII", t)
    if magic != TRAILER_MAGIC or fmt != 1 or z != 0 or crc32(t[:28]) != tc:
        return None
    return {"kind": kind, "len": ln, "crc": c, "board": board, "flags": flags, "base": base}


def parse_header(img):
    """The slot header at 0x40: {link, board, version, flags} or None."""
    h = img[HEADER_OFFSET:HEADER_OFFSET + 32]
    if len(h) < 32:
        return None
    magic, fmt, hlen, link, board, ver, flags = struct.unpack_from("<IHHIIII", h)
    if magic != HEADER_MAGIC or fmt != 1 or hlen != 32:
        return None
    return {"link": link, "board": board, "version": ver, "flags": flags}


def parse_commit(b):
    magic, fmt, slot, z, seq, ln, c, board, ver, rc = struct.unpack_from("<IHBBIIIIII", b)
    if magic != COMMIT_MAGIC or fmt != 1 or crc32(b[:28]) != rc or z or slot > 1 or board != BOARD_ID:
        return None
    if seq in (0, 0xFFFFFFFF) or ln < 0x80 or ln > SLOT_SIZE or ln % 4:
        return None
    return {"slot": slot, "seq": seq, "len": ln, "crc": c, "version": ver}


def slot_state(read_flash, s):
    """Slot s as stage 0 judges it (bootimage::slot::check): {usable, seq,
    version, tried, confirmed, fault}."""
    rec = read_flash(SLOT_RECORD[s], 0x40)
    tried = struct.unpack_from("<H", rec, REC_TRIAL)[0] != 0xFFFF
    confirmed = struct.unpack_from("<H", rec, REC_CONFIRM)[0] == CONFIRM_MARK
    st = {"usable": False, "seq": 0, "version": 0, "tried": tried, "confirmed": confirmed, "fault": None}
    c = parse_commit(rec)
    if not c:
        st["fault"] = "no commit record"
        return st
    st.update(seq=c["seq"], version=c["version"])
    img = read_flash(SLOT_BASE[s], c["len"])
    h = parse_header(img)
    sp, reset = struct.unpack_from("<II", img)
    code = SLOT_BASE[s] + 0x60
    if c["slot"] != s:
        st["fault"] = "record for the other slot"
    elif crc32(img) != c["crc"]:
        st["fault"] = "CRC"
    elif not h or h["link"] != SLOT_BASE[s] or h["board"] != BOARD_ID:
        st["fault"] = "header"
    elif sp & 7 or not 0x20000000 < sp <= 0x20010000 or not reset & 1 or not code <= reset < SLOT_BASE[s] + c["len"]:
        st["fault"] = "vectors"
    elif tried and not confirmed:
        st["fault"] = "failed its trial"
    else:
        st["usable"] = True
    return st


def select(a, b):
    """The slot stage 0 starts (bootimage::slot::select): 0, 1 or None."""
    if a["usable"] and b["usable"]:
        return 1 if b["seq"] > a["seq"] else 0
    return 0 if a["usable"] else 1 if b["usable"] else None


# ---------------------------------------------------------------- Modbus ---

ADDR = 0
STATUS, STATUS_N = 0xB000, 0x2A
UNLOCK, ANNOUNCE, CHUNK, COMMIT, ABORT = 0xB040, 0xB042, 0xB050, 0xB060, 0xB062
FLASH = 0xC000
KEY = (0x424C, 0x5550)
KEY_DOWNGRADE = (0x424C, 0x444E)  # also allows a version older than the running slot's
ABORT_VALUE = 0xAB07

STATES = ["idle", "unlocked", "receiving", "staged", "writing", "done", "failed"]
ERRORS = ["none", "wrong state", "bad key", "bad size", "out of order", "past the size", "bad chunk",
          "file CRC32", "trailer (missing, damaged, or its CRC32)", "slot header at 0x40", "another board",
          "this MCU (DEV_ID, flash size, core)", "linked for the slot stage 0 starts", "stack pointer",
          "reset vector", "a system vector", "stage 0's own check", "the slot stage 0 starts has not "
          "confirmed a start: restart first", "commit CRC32", "preconditions", "the slots changed since "
          "staging", "session timeout", "aborted", "erase (no read-back erased)", "program (flash error)",
          "verify (read-back differs)", "pack-log entry", "commit record", "stage 0 would not start it",
          "address guard (a bug)", "older than the running slot's version (send --allow-older to "
          "downgrade deliberately)"]
PHASES = ["-", "erase record page", "erase slot", "program", "verify", "pack-log entry", "commit record", "check"]
PRECONDITIONS = ["safe mode", "power-off requested", "pack switched off", "reset pending",
                 "lowest cell below the margin", "pack voltage below the margin",
                 "under-voltage protection or failure latched", "start-up window not over",
                 "update on the shared bus", "power hold off", "task watchdog not feeding",
                 "update task not running"]


class Exc(Exception):
    def __init__(self, code):
        super().__init__(f"Modbus exception {code}")
        self.code = code


def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c.to_bytes(2, "little")


def xfer(link, q, want, timeout=0.5):
    link.reset_input()
    link.sendall(q + crc16(q))
    r = link.read(want, timeout)
    if len(r) >= 5 and r[0] == q[0] and r[1] == q[1] | 0x80 and crc16(r[:3]) == r[3:5]:
        raise Exc(r[2])
    return r


def backoff(link, k):
    """A random pause before try k > 0: on a bus shared with another master
    (batlog), two that collided do not collide again in step."""
    if k:
        link.sleep(random.uniform(0.02, 0.15))


def read_regs(link, reg, n, tries=8):
    q = bytes([ADDR, 4]) + struct.pack(">HH", reg, n)
    for k in range(tries):
        backoff(link, k)
        r = xfer(link, q, 5 + 2 * n)
        if len(r) == 5 + 2 * n and r[1] == 4 and r[2] == 2 * n and crc16(r[:-2]) == r[-2:]:
            return r[3:-2]
    raise TimeoutError(f"no valid reply for 0x{reg:04X} n={n}")


def write_regs(link, reg, data, tries=3, timeout=0.5):
    """FC10 of `data` (even length) at reg; True on the echo. Raises Exc."""
    n = len(data) // 2
    q = bytes([ADDR, 0x10]) + struct.pack(">HHB", reg, n, 2 * n) + data
    for k in range(tries):
        backoff(link, k)
        r = xfer(link, q, 8, timeout)
        if r[:6] == q[:6] and r[6:8] == crc16(r[:6]):
            return True
    raise TimeoutError(f"no reply to the write of 0x{reg:04X}")


def words(*v):
    return b"".join(struct.pack(">H", x) for x in v)


def longs(*v):
    return b"".join(struct.pack(">I", x) for x in v)


def status(link):
    w = struct.unpack(f">{STATUS_N}H", read_regs(link, STATUS, STATUS_N))
    u32 = lambda i: w[i] << 16 | w[i + 1]
    return {"version": w[0], "state": w[1], "error": w[2], "failing": w[3], "size": u32(4), "crc": u32(6),
            "received": u32(8), "active": w[0xA], "target": w[0xB], "phase": w[0xC], "programmed": u32(0xD),
            "error_addr": u32(0xF), "live": w[0x11], "idcode": u32(0x12), "cpuid": u32(0x14),
            "seq": u32(0x16), "staging": w[0x18], "chunk_max": w[0x19], "stage0": w[0x1A],
            "flash_kb": w[0x1B], "stage0_active": w[0x1C], "slots": [slot_words(w[0x20 + 5 * k:0x25 + 5 * k]) for k in (0, 1)]}


def slot_words(v):
    """A slot's status words (0xB020 / 0xB025) as the firmware read them."""
    flags, fault = v[0] & 0xFF, v[0] >> 8
    return {"usable": bool(flags & 1), "tried": bool(flags & 2), "confirmed": bool(flags & 4),
            "fault": FAULTS[fault - 1] if 0 < fault <= len(FAULTS) else None,
            "seq": v[1] << 16 | v[2], "version": v[3] << 16 | v[4]}


def slot_text(st):
    if st["usable"]:
        return (f"usable, sequence {st['seq']}, version {st['version']:06X}, "
                f"{'confirmed' if st['confirmed'] else 'tried, not confirmed' if st['tried'] else 'not started yet'}")
    return f"not usable ({st['fault']})" + (f", sequence {st['seq']}" if st["seq"] else "")


def read_flash(link, addr, n):
    """n bytes of pages 4-15 from addr (both even), through 0xC000."""
    out = b""
    while len(out) < n:
        k = min(125, (n - len(out) + 1) // 2)
        a = addr + len(out)
        out += read_regs(link, FLASH + (a - REGION) // 2, k)
    return out[:n]


def bits_text(v, names):
    return ", ".join(n for b, n in enumerate(names) if v >> b & 1) or "none"


def describe(st):
    slot = lambda v: {0: "none", 1: "A", 2: "B"}.get(v, v)
    lines = [f"channel v{st['version']}: {STATES[st['state']] if st['state'] < len(STATES) else st['state']}, "
             f"last error: {err_text(st['error'])}"
             + (f" at 0x{st['error_addr']:08X}" if st["error_addr"] else ""),
             (f"stage 0 starts slot {slot(st['active'])}; target {slot(st['target'])} (sequence {st['seq']})"
              if st["stage0_active"] else
              f"stage 0 is not installed: no slot runs (the Seplos bootloader starts the application); "
              f"a slot written now is the install's staging (always A) for `blupdate.py install`"),
             f"slot A (as the firmware read it): {slot_text(st['slots'][0])}",
             f"slot B: {slot_text(st['slots'][1])}",
             f"received {st['received']} of {st['size']} bytes (CRC32 {st['crc']:08X}); "
             f"write: {PHASES[st['phase']] if st['phase'] < len(PHASES) else st['phase']}, {st['programmed']} bytes",
             f"preconditions failing now: {bits_text(st['live'], PRECONDITIONS)}"
             + (f"; at the last check: {bits_text(st['failing'], PRECONDITIONS)}" if st["failing"] else ""),
             f"MCU: IDCODE {st['idcode']:08X}, CPUID {st['cpuid']:08X}, {st['flash_kb']} KB; staging "
             f"{st['staging']} bytes, chunks up to {st['chunk_max']}; stage-0 install "
             f"{'built in' if st['stage0'] else 'not built'}"]
    return "\n".join(lines)


def err_text(e):
    return ERRORS[e] if e < len(ERRORS) else str(e)


def show_slots(link, say=print):
    """Both slots read back through the flash window and judged here as
    stage 0 judges them."""
    rf = lambda a, n: read_flash(link, a, n)
    sts = [slot_state(rf, k) for k in (0, 1)]
    for k in (0, 1):
        say(f"slot {NAMES[k]} (read back): {slot_text(sts[k])}")
    c = select(*sts)
    if not status(link)["stage0_active"]:
        say("stage 0 is not installed: the Seplos bootloader starts the application, no slot runs")
    else:
        say(f"stage 0's choice: {NAMES[c] if c is not None else 'none (the Seplos bootloader path)'}")
    return c, sts


# --------------------------------------------------------------- session ---

class Failed(Exception):
    pass


def pick(images, target):
    """The file for slot `target` (0 A, 1 B) among `images` (bytes)."""
    for img in images:
        t, h = parse_trailer(img), parse_header(img)
        if not t or t["kind"] != 2 or t["len"] + TRAILER_LEN != len(img) or not h:
            raise Failed("not a bootloader slot file (trailer, header): tools/osbl/osbl.py build makes them")
        if h["link"] == SLOT_BASE[target] and t["base"] == SLOT_BASE[target]:
            return img, h, t
    raise Failed(f"no file for slot {NAMES[target]} (the slot stage 0 does not start): "
                 f"send slot_{NAMES[target].lower()}.bin")


def send(link, img, chunk, say, key=KEY):
    write_regs(link, UNLOCK, words(*key))
    try:
        write_regs(link, ANNOUNCE, longs(len(img), crc32(img)))
    except (Exc, TimeoutError):
        # Taken, and only the echo lost (a repeat is refused)?
        st = status(link)
        if not (st["state"] == 2 and st["size"] == len(img) and st["crc"] == crc32(img)):
            raise Failed(f"announce refused: {err_text(st['error'])}")
    off, t0, resyncs = 0, link.time(), 0
    while off < len(img):
        part = img[off:off + chunk]
        try:
            write_regs(link, CHUNK, words(off) + part, tries=4)
            off += len(part)
        except (Exc, TimeoutError) as e:
            st = status(link)
            if st["state"] != 2 or resyncs >= 20:
                raise Failed(f"chunk at {off}: {e}; firmware: {STATES[st['state']]}, {err_text(st['error'])}")
            resyncs += 1
            off = st["received"]
            say(f"chunk: {e}; resuming at {off}")
        if off % (chunk * 10) < chunk:
            say(f"  sent {off} of {len(img)} bytes")
    say(f"sent {len(img)} bytes in {link.time() - t0:.1f} s")


def session(link, images, chunk=240, say=None, wait_s=60.0, allow_older=False):
    """The whole update (module docs); returns the slot written. Raises
    Failed with the reason."""
    say = say or getattr(link, "say", print)
    st = status(link)
    if st["version"] != 1:
        raise Failed(f"channel version {st['version']}, this tool knows 1")
    if st["state"] == 4:
        raise Failed("the firmware is writing a slot already")
    if st["live"]:
        raise Failed(f"preconditions failing: {bits_text(st['live'], PRECONDITIONS)}")
    if not st["stage0_active"]:
        # No stage 0: no slot runs; slot A is the install's staging (the
        # firmware targets it every time, no confirm needed).
        target = 0
        active = None
    else:
        target = {0: 0, 1: 1, 2: 0}[st["active"]]
        active = st["slots"][st["active"] - 1] if st["active"] else None
    if active and not active["confirmed"]:
        raise Failed(f"slot {NAMES[st['active'] - 1]} (stage 0 starts it) has not confirmed a start: "
                     f"restart the pack first")
    img, h, t = pick(images, target)
    if active and h["version"] < active["version"] and not allow_older:
        raise Failed(f"version {h['version']:06X} is older than the running slot's {active['version']:06X} "
                     f"(--allow-older to downgrade deliberately)")
    say(f"stage 0 starts {('none', 'A', 'B')[st['active']]}; writing slot {NAMES[target]}: version "
        f"{h['version']:06X}, {t['len']} bytes + trailer")
    chunk = min(chunk, st["chunk_max"])
    send(link, img, chunk, say, KEY_DOWNGRADE if allow_older else KEY)
    st = status(link)
    if st["state"] != 3:
        raise Failed(f"not staged: {STATES[st['state']]}, {err_text(st['error'])}")
    if st["target"] != target + 1:
        raise Failed(f"the firmware's target is {st['target']}, not {NAMES[target]}")
    try:
        write_regs(link, COMMIT, longs(crc32(img)))
    except (Exc, TimeoutError):
        st = status(link)
        # Taken, and only the echo lost: the write is under way.
        if st["state"] not in (4, 5):
            raise Failed(f"commit refused: {err_text(st['error'])}"
                         + (f" ({bits_text(st['failing'], PRECONDITIONS)})" if st["failing"] else ""))
    t0, last = link.time(), None
    while True:
        link.sleep(0.2)
        try:
            st = status(link)
        except TimeoutError:
            if link.time() - t0 > wait_s:
                raise Failed("no status while writing")
            continue
        now = (st["phase"], st["programmed"] // 2048)
        if now != last and st["state"] == 4:
            say(f"  writing: {PHASES[st['phase']]}, {st['programmed']} bytes")
            last = now
        if st["state"] != 4:
            break
        if link.time() - t0 > wait_s:
            raise Failed("the write did not end")
    if st["state"] != 5:
        raise Failed(f"write failed: {err_text(st['error'])} at 0x{st['error_addr']:08X}"
                     + (f" ({bits_text(st['failing'], PRECONDITIONS)})" if st["failing"] else "")
                     + "; the old slot stays")
    say(f"written in {link.time() - t0:.1f} s; reading it back")
    verify(link, img, t, target, say)
    return target


def verify(link, img, t, target, say):
    rf = lambda a, n: read_flash(link, a, n)
    got = rf(SLOT_BASE[target], len(img))
    if got != img:
        bad = next(i for i in range(len(img)) if got[i] != img[i])
        raise Failed(f"the slot differs from the file at 0x{SLOT_BASE[target] + bad:08X}")
    c = parse_commit(rf(SLOT_RECORD[target], 32))
    if not c or c["slot"] != target or c["len"] != t["len"] or c["crc"] != t["crc"]:
        raise Failed("no valid commit record for the file")
    sts = [slot_state(rf, k) for k in (0, 1)]
    ch = select(*sts)
    if ch != target:
        raise Failed(f"stage 0 would start {NAMES[ch] if ch is not None else 'none'}, not {NAMES[target]}")
    if status(link)["stage0_active"]:
        say(f"verified: slot {NAMES[target]} = the file, commit record sequence {c['seq']}; "
            f"stage 0 starts it at the next start (once, as a trial, until it confirms)")
    else:
        say(f"verified: slot {NAMES[target]} = the file, commit record sequence {c['seq']}; "
            f"inactive: stage 0 is not installed (this slot is the staging for `blupdate.py install`)")


# ------------------------------------------------------------------ links ---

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

    def reset_input(self):
        self.termios.tcflush(self.fd, self.termios.TCIFLUSH)

    def sendall(self, b):
        os.write(self.fd, b)

    def read(self, n, timeout):
        import select
        buf, end = b"", time.time() + timeout
        while len(buf) < n and time.time() < end:
            r, _, _ = select.select([self.fd], [], [], 0.01)
            if r:
                buf += os.read(self.fd, n - len(buf))
        return buf

    sleep = staticmethod(time.sleep)
    time = staticmethod(time.time)
    say = staticmethod(print)


class Tcp(Serial):
    """Listens on 127.0.0.1:PORT for the emulator's bridge (emu_bridge
    --bridge 127.0.0.1:PORT), as rust_log.py and osettings.py do."""

    def __init__(self, port):
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", port))
        srv.listen(1)
        self.s, _ = srv.accept()
        self.s.settimeout(0.01)

    def reset_input(self):
        try:
            while self.s.recv(4096):
                pass
        except socket.timeout:
            pass

    def sendall(self, b):
        self.s.sendall(b)

    def read(self, n, timeout):
        buf, end = b"", time.time() + timeout
        while len(buf) < n and time.time() < end:
            try:
                d = self.s.recv(n - len(buf))
                if not d:
                    break
                buf += d
            except socket.timeout:
                pass
        return buf


# The stage-0 install (the installer image, feature `stage0-install`,
# src/platform/bl_update/stage0_glue.rs, bootimage::install): its own
# unlock, stage 0 into the staging buffer, the commit runs the install's
# half-word programs at once (bootloader/DESIGN.md, "The zero-erase
# install"); from the boot-window bootloader (variant 1) or a stock Seplos
# one (variant 2). tools/install_openseplos.py runs the whole move.
S0_UNLOCK, S0_SIZE, S0_CHUNK, S0_COMMIT, S0_STATUS = 0xB070, 0xB072, 0xB074, 0xB076, 0xB030
S0_STATES = {0: "idle", 1: "unlocked", 2: "receiving", 3: "staged", 4: "installed", 5: "failed"}
S0_ERRORS = {
    1: "stage 0's size", 2: "pages 0-3 are not a Seplos bootloader the installer knows",
    3: "the gap, the window or stage 0's area holds something else", 4: "no usable slot A, or slot B in use",
    5: "the marker word is neither 'BOOT' nor switched", 6: "the application's record",
    7: "not the stage 0 this firmware was built with", 8: "a half-word program failed",
    0x20: "not in a state to take this", 0x21: "CRC mismatch", 0x22: "chunk out of order",
    0x23: "the pack's preconditions fail now"}
S0_STEPS = ("code (landing pad, stage 0; stock: trampoline, window)", "window bcc", "window pop", "app record",
            "marker switch", "stock: data zeroed", "stock: loop branch zeroed")
S0_VARIANTS = {0: "unknown (the install refuses it)", 1: "the boot-window bootloader", 2: "the stock Seplos bootloader"}
# bootimage::install::step::all
S0_ALL = {1: 0x1F, 2: 0x7F}


def s0_status(link):
    w = struct.unpack(">9H", read_regs(link, S0_STATUS, 9))
    return {"state": w[0], "error": w[1], "size": w[2] << 16 | w[3],
            "received": w[4] << 16 | w[5], "steps": w[6], "programs": w[7], "variant": w[8]}


def s0_text(s):
    done = [n for i, n in enumerate(S0_STEPS) if s["steps"] >> i & 1]
    err = f", error {s['error']}: {S0_ERRORS.get(s['error'], '?')}" if s["error"] else ""
    return (f"stage-0 install: {S0_STATES.get(s['state'], s['state'])}{err}; {s['programs']} programs; "
            f"bootloader: {S0_VARIANTS.get(s['variant'], s['variant'])}; "
            f"steps done in flash: {', '.join(done) if done else 'none'}")


def install(link, s0, say=print, steps=None):
    """The one-time stage-0 install, after slot A is written and checked.
    `steps`: the step bits expected after it (default: all of the variant
    the firmware found)."""
    st = status(link)
    if not st["stage0"]:
        raise Failed("this firmware has no stage-0 install (the installer image, --features stage0-install)")
    if st["live"]:
        raise Failed("preconditions fail now: " + bits_text(st["live"], PRECONDITIONS))
    s = s0_status(link)
    say(s0_text(s))
    if s["variant"] not in S0_ALL:
        raise Failed("the Seplos bootloader is not one the installer knows: nothing written")
    show_slots(link, say)
    W = lambda reg, data: write_regs(link, reg, data)
    W(S0_UNLOCK, words(0x5330, 0x494E))
    W(S0_SIZE, longs(len(s0), crc32(s0)))
    for off in range(0, len(s0), 240):
        W(S0_CHUNK, words(off) + s0[off:off + 240])
    s = s0_status(link)
    if s["state"] != 3:
        raise Failed("stage 0 not staged: " + s0_text(s))
    say(f"stage 0 staged ({len(s0)} bytes, CRC32 {crc32(s0):08X}); committing")
    try:
        write_regs(link, S0_COMMIT, longs(crc32(s0)), timeout=3.0)
    except (Exc, TimeoutError):
        s = s0_status(link)
        if s["state"] != 4:
            raise Failed("commit refused: " + s0_text(s))
    s = s0_status(link)
    say(s0_text(s))
    want = steps if steps is not None else S0_ALL[s["variant"]]
    if s["state"] != 4 or s["steps"] != want:
        raise Failed("not installed: " + s0_text(s))
    say("installed: from the next start every start runs stage 0 -> slot A -> the application")


def main():
    global ADDR
    a = sys.argv[1:]
    opt = lambda k, d=None: a[a.index(k) + 1] if k in a else d
    ADDR = int(opt("--addr", "0"), 0)
    if "--serial" in a:
        link = Serial(opt("--serial"), int(opt("--baud", "19200")))
    elif "--tcp" in a:
        link = Tcp(int(opt("--tcp")))
    else:
        sys.exit(__doc__)
    if "--tcp" in a and "--baud" in a:
        pass  # the bridge carries the guest's baud
    skip = {"--serial", "--tcp", "--baud", "--addr", "--chunk"}
    args, it = [], iter(a)
    for x in it:
        if x in skip:
            next(it)
        else:
            args.append(x)
    cmd = args[0] if args else "status"
    try:
        if cmd == "status":
            print(describe(status(link)))
            show_slots(link)
        elif cmd == "send":
            images = [open(p, "rb").read() for p in args[1:] if p != "--allow-older"]
            if not images:
                sys.exit("send: one image, or one per slot")
            session(link, images, chunk=int(opt("--chunk", "240")), allow_older="--allow-older" in args)
        elif cmd == "install":
            if len(args) != 2:
                sys.exit("install: the stage 0 image (target/osbl/stage0.bin)")
            install(link, open(args[1], "rb").read())
        elif cmd == "abort":
            write_regs(link, ABORT, words(ABORT_VALUE))
            print(describe(status(link)))
        else:
            sys.exit(__doc__)
    except Exc as e:
        st = status(link)
        sys.exit(f"refused (exception {e.code}): {err_text(st['error'])}")
    except Failed as e:
        sys.exit(f"FAILED: {e}")


if __name__ == "__main__":
    main()
