#!/usr/bin/env python3
"""Move a Seplos BMS 3.0 (48V 200A board, STM32F105-class MCU) to OpenSeplos
and its Rust bootloader over the RS485 port, with a USB-RS485 adapter. No
debugger, no Windows tool. Python 3 standard library only (no pyserial).

    install_openseplos.py --serial /dev/ttyUSB0 check     # look only, change nothing (the default)
    install_openseplos.py --serial /dev/ttyUSB0 install   # the whole sequence; run it again to resume
    install_openseplos.py --serial /dev/ttyUSB0 recover   # a pack that only answers its bootloader
    install_openseplos.py --serial /dev/ttyUSB0 flash [--image F]
                                                          # one image (default the normal one) through
                                                          # whichever bootloader, nothing else
    install_openseplos.py --tcp 9900 ...                  # the emulator's UART4 bridge
                                                          # (emu_bridge --bridge 127.0.0.1:9900)

Options: --dir D (the pack's files; default: this script's directory, else
the repository's target/), --state-dir D (the config backup; default
./openseplos-install-state), --skip-slot-b (leave the second bootloader
slot empty), --no-app-update (an installed pack: keep its application),
--change-board (an installed pack that runs another board's OpenSeplos
build, e.g. a 48200-v11 build on a 48200 V10: replace it with this pack's;
without it the program stops there),
--yes (no questions), --wait-scale F (every wait F times longer: slow
links, the emulator). `recover`: --normal (the normal image even if this
state directory has not seen the install), --image F (an image of your
choice, e.g. the Seplos firmware's .ehex).

What `install` does, each step checked before the next, and what it finds
done it does not do again:

 1. Finds out what runs: the Seplos (C) firmware, OpenSeplos, the
    OpenSeplos installer, or only a bootloader.
 2. Saves the configuration (Modbus 0x1300, 0x1700) to the state directory
    (once: a later run keeps the first backup).
 3. Flashes the installer image through the Seplos bootloader (the same
    protocol as UpdateBMS). The pack's outputs are off from the request
    until the new firmware runs (about 2 minutes at 19200 baud).
 4. The installer checks the Seplos bootloader (exact fingerprints; it
    refuses anything it does not know, before writing anything), then:
    slot A of the Rust bootloader (blupdate's channel), then the install
    (a few hundred half-word programs, no page erase; every state boots).
 5. Restarts the pack: it now starts through stage 0 and slot A; waits
    until the installer has confirmed slot A (60 s of healthy running).
 6. Flashes the normal OpenSeplos image (now through the Rust bootloader),
    checks the pack says it was started by the Rust bootloader after a
    download, and compares the configuration with the backup.
 7. Writes slot B (a second bootloader copy, the fallback), restarts,
    waits until it is confirmed.

Exit status 0: done (or, for check, the report). 1: stopped with the
reason printed; the pack runs what it ran before or what the last step left
(every step leaves a pack that starts), and the next run resumes.
"""
import json
import os
import select
import socket
import struct
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import blupdate as B  # noqa: E402

WAIT = 1.0  # --wait-scale


def say(*a):
    print(*a, flush=True)


class Stop(Exception):
    """The run stops here: the message says why and what to do."""


# -------------------------------------------------------------- the links ---

class Serial:
    """The RS485 adapter, 8N1 at 19200, through termios."""

    def __init__(self, dev, baud=19200):
        import termios
        self.termios = termios
        self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = {9600: termios.B9600, 19200: termios.B19200, 115200: termios.B115200}[baud]
        a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def reset_input(self):
        self.termios.tcflush(self.fd, self.termios.TCIFLUSH)

    def sendall(self, b):
        while b:
            select.select([], [self.fd], [], 1.0)
            b = b[os.write(self.fd, b):]

    def read(self, n, timeout):
        buf, end = b"", time.time() + timeout
        while len(buf) < n and time.time() < end:
            r, _, _ = select.select([self.fd], [], [], 0.01)
            if r:
                buf += os.read(self.fd, n - len(buf))
        return buf

    def reconnected(self):
        return False

    sleep = staticmethod(time.sleep)
    time = staticmethod(time.time)
    say = staticmethod(say)


class Tcp(Serial):
    """Listens on 127.0.0.1:PORT for the emulator bridge. The emulator
    re-executes after every reset and its bridge connects again: the newest
    connection is taken whenever one waits."""

    def __init__(self, port):
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(4)
        say(f"waiting for the emulator bridge on 127.0.0.1:{port} ...")
        self.s = self.srv.accept()[0]
        self.s.settimeout(0.01)
        self._new = False

    def _take_newest(self, wait=0.0):
        r, _, _ = select.select([self.srv], [], [], wait)
        if not r:
            return False
        try:
            self.s.close()
        except OSError:
            pass
        self.s = self.srv.accept()[0]
        self.s.settimeout(0.01)
        self._new = True
        return True

    def reconnected(self):
        n, self._new = self._new, False
        return n

    def reset_input(self):
        self._take_newest()
        try:
            while self.s.recv(4096):
                pass
        except (socket.timeout, BlockingIOError):
            pass
        except OSError:
            self._take_newest(5)

    def sendall(self, b):
        self._take_newest()
        try:
            self.s.sendall(b)
        except OSError:
            if self._take_newest(8):
                self.s.sendall(b)

    def read(self, n, timeout):
        buf, end = b"", time.time() + timeout
        while len(buf) < n and time.time() < end:
            try:
                d = self.s.recv(n - len(buf))
                if not d:
                    self._take_newest(max(0.0, end - time.time()))
                    continue
                buf += d
            except socket.timeout:
                if self._take_newest():
                    buf = b""
            except OSError:
                self._take_newest(max(0.0, end - time.time()))
        return buf


# ----------------------------------------------------------------- Modbus ---

def modbus(link, q, want, timeout=0.6):
    link.reset_input()
    link.sendall(q + B.crc16(q))
    return link.read(want, timeout)


def read_input(link, reg, n, tries=4):
    """FC04: the data bytes, None on an exception (a register it does not
    have), TimeoutError without an answer."""
    q = bytes([B.ADDR, 4]) + struct.pack(">HH", reg, n)
    for k in range(tries):
        r = modbus(link, q, 5 + 2 * n)
        if len(r) >= 5 and r[1] == 0x84 and B.crc16(r[:3]) == r[3:5]:
            return None
        if len(r) == 5 + 2 * n and r[1] == 4 and r[2] == 2 * n and B.crc16(r[:-2]) == r[-2:]:
            return r[3:-2]
        link.sleep(0.1 + 0.1 * k)
    raise TimeoutError(f"no answer to FC04 0x{reg:04X}")


def write_one(link, reg, value, tries=3):
    """FC10 of one register; True on its echo."""
    q = bytes([B.ADDR, 0x10]) + struct.pack(">HHBH", reg, 1, 2, value)
    for _ in range(tries):
        r = modbus(link, q, 8, 1.0)
        if r[:6] == q[:6] and r[6:8] == B.crc16(r[:6]):
            return True
        link.sleep(0.3)
    return False


def app_answers(link):
    try:
        return read_input(link, 0x1700, 0x33, tries=2) is not None
    except TimeoutError:
        return False


def wait_app(link, secs, what="the firmware"):
    """Until the application answers Modbus (0x1700)."""
    t0 = time.time()
    while time.time() - t0 < secs * WAIT:
        if app_answers(link):
            say(f"{what} answers after {time.time() - t0:.0f} s")
            return True
        link.sleep(1.0)
    return False


# --------------------------------------------- the Seplos bootloader protocol ---
# UpdateBMS's "Online Upgrade" (and the Rust bootloader's, the same):
# Modbus 0x1519 = 0x55AA to the application, then frames
# "::::" CID1 CID2 CID3 LEN(BE) ADR(BE) DATA CHK(BE) "\r\r\r\r", CHK = the
# two's complement of the byte sum; replies CID3 'B' ok, 'N' + an error byte.

def frame(cid, data=b"", adr=0):
    body = cid.encode() + len(data).to_bytes(2, "big") + adr.to_bytes(2, "big") + data
    return b"::::" + body + ((-sum(body)) & 0xFFFF).to_bytes(2, "big") + b"\r\r\r\r"


def boot_cmd(link, cid, data=b"", adr=0, timeout=4.0):
    link.reset_input()
    link.sendall(frame(cid, data, adr))
    buf, end = b"", time.time() + timeout
    while time.time() < end:
        buf += link.read(1, 0.05) if len(buf) < 17 else link.read(17 + int.from_bytes(buf[7:9], "big") - len(buf), 0.05)
        i = buf.find(b"::::")
        if i > 0:
            buf = buf[i:]
        if len(buf) >= 17 and buf.startswith(b"::::"):
            n = int.from_bytes(buf[7:9], "big")
            if len(buf) >= 17 + n:
                if int.from_bytes(buf[11 + n:13 + n], "big") != (-sum(buf[4:11 + n])) & 0xFFFF:
                    raise RuntimeError(f"{cid}: garbled reply")
                return chr(buf[6]), buf[11:11 + n]
    raise TimeoutError(f"{cid}: no reply")


def parse_hex(path):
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
    return mem


def image_of(path):
    """The image from 0x08008000 (an .ehex from tools/mkimage.py: no gaps)."""
    mem = parse_hex(path)
    lo, hi = min(mem), max(mem) + 1
    if lo != 0x08008000 or len(mem) != hi - lo:
        raise Stop(f"{path}: not an application image from tools/mkimage.py (starts 0x{lo:08X}, gaps)")
    return bytes(mem[a] for a in range(lo, hi))


def bootloader_answers(link):
    try:
        c, _ = boot_cmd(link, "RFL", timeout=1.0)
        return c == "B"
    except (RuntimeError, TimeoutError):
        return False


def flash_image(link, path, enter=True):
    """The whole update: 0x1519 (unless already in download mode), RFL,
    WFE, WFD packets, WFG. True when WFG was answered."""
    img = image_of(path)
    say(f"flashing {os.path.basename(path)}: {len(img)} bytes")
    if enter:
        q = bytes([B.ADDR, 0x10, 0x15, 0x19, 0x00, 0x01, 0x02, 0x55, 0xAA])
        for k in range(5):
            r = modbus(link, q, 8, 3.0)
            if r[:6] == q[:6]:
                break
            say(f"  0x1519: {'no reply' if not r else r.hex()}, again")
            link.sleep(1)
        else:
            raise Stop("the firmware did not acknowledge the request for the bootloader (0x1519)")
        say("  the firmware hands over to the bootloader (outputs off until the new firmware runs)")
        link.sendall(b"~260046450006010600FD25\r")  # UpdateBMS's ASCII fallback
    t0 = time.time()
    while True:
        try:
            c, d = boot_cmd(link, "RFL", timeout=0.5)
            if c == "B":
                break
        except (RuntimeError, TimeoutError):
            pass
        if time.time() - t0 > 60 * WAIT:
            raise Stop("the bootloader did not answer (RFL) within a minute; run `recover`")
    size = int.from_bytes(d, "big") or 2048
    say(f"  bootloader answers after {time.time() - t0:.1f} s, packets of {size} bytes")
    c, d = boot_cmd(link, "WFE", timeout=10.0)
    if c != "B":
        raise Stop(f"WFE refused ({d.hex()}); run `recover`")
    t0, n = time.time(), (len(img) + size - 1) // size
    for k in range(n):
        off = k * size
        part = img[off:off + size]
        adr = ((0x08008000 + off) & 0xFFFFF) >> 4
        for attempt in range(4):
            try:
                c, d = boot_cmd(link, "WFD", part, adr, timeout=6.0)
                if c == "B":
                    break
                err = f"N {d.hex()}"
            except (RuntimeError, TimeoutError) as e:
                err = str(e)
            say(f"  packet {k + 1}/{n}: {err}, again")
            link.sleep(1.5)
        else:
            raise Stop(f"packet {k + 1} at 0x{0x08008000 + off:08X} failed 4 times; run `recover`")
        if k % 10 == 9 or k == n - 1:
            say(f"  {k + 1}/{n} packets ({time.time() - t0:.0f} s)")
    c, d = boot_cmd(link, "WFG", timeout=10.0)
    if c != "B":
        raise Stop(f"WFG refused ({d.hex()}): the image is not in flash as sent; run `recover`")
    say("  WFG: written, the pack starts the new firmware")
    return True


# ------------------------------------------------------------- the pack ---

def pack_files(d):
    """The pack's files in d: the images, the slots, stage 0, the manifest."""
    names = os.listdir(d)
    pick = lambda pred: next((os.path.join(d, n) for n in sorted(names) if pred(n)), None)
    f = {
        "installer": pick(lambda n: n.endswith(".ehex") and "installer" in n),
        "normal": pick(lambda n: n.endswith(".ehex") and "installer" not in n),
        "slot_a": pick(lambda n: n == "slot_a.bin"),
        "slot_b": pick(lambda n: n == "slot_b.bin"),
        "stage0": pick(lambda n: n == "stage0.bin"),
        "manifest": pick(lambda n: n == "manifest.json"),
    }
    missing = [k for k, v in f.items() if v is None and k != "manifest"]
    return f, missing


def find_pack(arg):
    for d in ([arg] if arg else [HERE, os.path.join(HERE, "..", "target", "openseplos-installer")]):
        if d and os.path.isdir(d):
            f, missing = pack_files(d)
            if not missing:
                return d, f
            if arg:
                raise Stop(f"{d}: missing {', '.join(missing)}")
    raise Stop("the pack's files not found (--dir)")


# ------------------------------------------------------------- the state ---

STATES = {
    "c": "a Seplos (C) firmware, or a firmware without the OpenSeplos update channel",
    "normal": "OpenSeplos, without the Rust bootloader",
    "installer": "the OpenSeplos installer, the Rust bootloader not installed yet",
    "installer-done": "the OpenSeplos installer, the Rust bootloader installed",
    "installed": "OpenSeplos with the Rust bootloader",
    "bootloader": "no firmware answers; a bootloader does (download mode)",
    "silent": "nothing answers",
}
VARIANTS = {0: "not one the installer knows", 1: "Seplos with the boot window", 2: "Seplos as from the factory"}
STEP_NAMES = ["code (landing pad, stage 0; stock: trampoline, window)", "window bcc", "window pop",
              "application record", "marker switched", "stock: data zeroed", "stock: loop branch zeroed"]


def handover_text(h):
    if h >> 8 != 0xB0:
        return "not started by the Rust bootloader"
    return (f"started by the Rust bootloader in slot {'AB'[h & 3] if h & 3 < 2 else h & 3}"
            + (", after a download" if h & 8 else "") + (", window" if h & 4 else "") + (", on its trial" if h & 16 else ""))


def detect(link):
    """What runs, with what the channel says."""
    s = {"kind": "silent"}
    if not wait_app(link, 5, "the firmware"):
        if bootloader_answers(link):
            s["kind"] = "bootloader"
        return s
    s["identity"] = read_input(link, 0x1700, 0x33)
    try:
        st = B.status(link) if read_input(link, 0xB000, 1) is not None else None
    except TimeoutError:
        st = None
    if st is None or st["version"] != 1:
        s["kind"] = "c"
        return s
    s["status"] = st
    w = read_input(link, 0xB01D, 2)
    s["handover"], s["unconfirmed"] = struct.unpack(">HH", w) if w else (0, 0)
    hdr = read_input(link, 0x8000, 12)
    s["build"] = hdr[16:24].decode("ascii", "replace").strip() if hdr else "?"
    v = read_input(link, 0xA00C, 4)  # the version, since 2.0.0 (older builds: 0)
    v = struct.unpack(">4H", v) if v else (0, 0, 0, 0)
    # flags: bit 0 a pre-release, bit 1 a V10 board's build, bit 2 a 48100
    # build (both: 48100-v10; neither: 48200-v11) (src/board.rs)
    board = (('48100-v10' if v[3] & 2 else '48100-v11') if v[3] & 4 else '48200-v10' if v[3] & 2 else '48200-v11')
    s["version"] = (f"{v[0]}.{v[1]}.{v[2]}{'-pre' if v[3] & 1 else ''} {board}"
                    if any(v[:3]) else None)
    s["board"] = board if any(v[:3]) else None
    if st["stage0"]:
        w = struct.unpack(">9H", read_input(link, 0xB030, 9))
        s["install"] = {"state": w[0], "error": w[1], "steps": w[6], "programs": w[7], "variant": w[8]}
        s["kind"] = "installer-done" if st["stage0_active"] else "installer"
    else:
        s["kind"] = "installed" if st["stage0_active"] else "normal"
    return s


def report(s):
    say(f"the pack runs: {STATES[s['kind']]}")
    if "identity" in s:
        ident = s["identity"].replace(b"\0", b" ").decode("ascii", "replace").strip()
        say(f"  identity (0x1700): {ident[:60]}")
    if "status" in s:
        st = s["status"]
        ver = f"OpenSeplos {s['version']} (build {s['build']})" if s.get("version") else f"build {s['build']}"
        say(f"  {ver}; {handover_text(s['handover'])}")
        for k in (0, 1):
            say(f"  slot {'AB'[k]}: {B.slot_text(st['slots'][k])}")
        if st["live"]:
            say(f"  preconditions failing now: {B.bits_text(st['live'], B.PRECONDITIONS)}")
    if "install" in s:
        i = s["install"]
        done = [n for b, n in enumerate(STEP_NAMES) if i["steps"] >> b & 1]
        say(f"  the Seplos bootloader: {VARIANTS.get(i['variant'], i['variant'])}")
        say(f"  install steps done: {', '.join(done) or 'none'}")
        if i["error"]:
            say(f"  last install error: {i['error']} ({B.S0_ERRORS.get(i['error'], '?')})")


# ------------------------------------------------------------ the config ---

LIVE_WORDS = {0x59, 0x5A}  # 0x1359/0x135A: live full / remaining capacity
VERSION_BYTES = {0x28, 0x29}  # 0x1700: the serial's first two characters = the firmware version


def read_config(link):
    return {"config": read_input(link, 0x1300, 0x6A).hex(), "identity": read_input(link, 0x1700, 0x33).hex()}


def backup(link, state_dir, s):
    p = os.path.join(state_dir, "backup.json")
    if os.path.exists(p):
        say(f"configuration backup: {p} (from the first run, kept)")
        return
    os.makedirs(state_dir, exist_ok=True)
    c = read_config(link)
    c.update(time=time.strftime("%Y-%m-%d %H:%M:%S"), firmware=s["kind"], build=s.get("build"))
    json.dump(c, open(p, "w"), indent=1)
    say(f"configuration saved to {p}")


def compare_config(link, state_dir):
    p = os.path.join(state_dir, "backup.json")
    if not os.path.exists(p):
        say("no configuration backup to compare with")
        return True
    old, new = json.load(open(p)), read_config(link)
    diffs = []
    oc, nc = bytes.fromhex(old["config"]), bytes.fromhex(new["config"])
    for w in range(0x6A):
        if w not in LIVE_WORDS and oc[2 * w:2 * w + 2] != nc[2 * w:2 * w + 2]:
            diffs.append(f"0x{0x1300 + w:04X}: {oc[2 * w:2 * w + 2].hex()} -> {nc[2 * w:2 * w + 2].hex()}")
    oi, ni = bytes.fromhex(old["identity"]), bytes.fromhex(new["identity"])
    for k in range(len(oi)):
        if k not in VERSION_BYTES and oi[k] != ni[k]:
            diffs.append(f"identity byte {k}: {oi[k]:02x} -> {ni[k]:02x}")
    if diffs:
        say("CONFIGURATION DIFFERS from the backup:")
        for d in diffs:
            say(f"  {d}")
        say(f"  (the backup is in {p}; set the values again with BMS-Studio if they matter)")
        return False
    say("configuration: the same as before (0x1300, the identity; live capacities and the version characters aside)")
    return True


# ------------------------------------------------------------- the steps ---

def wait_ready(link, secs=90):
    """Until the channel's preconditions all hold (start-up window over...)."""
    t0 = time.time()
    while True:
        st = B.status(link)
        if not st["live"]:
            return st
        if time.time() - t0 > secs * WAIT:
            raise Stop(f"the pack is not ready: {B.bits_text(st['live'], B.PRECONDITIONS)}")
        link.sleep(2)


def restart(link):
    say("restarting the pack (Modbus 0x1518)")
    if not write_one(link, 0x1518, 0x55AA):
        raise Stop("no echo to the restart (0x1518)")
    link.sleep(3)
    if not wait_app(link, 90, "the firmware"):
        raise Stop("the firmware does not answer after the restart; run this tool again (check)")


def slot_matches(link, k, img):
    t = B.parse_trailer(img)
    got = B.read_flash(link, B.SLOT_BASE[k], len(img))
    c = B.parse_commit(B.read_flash(link, B.SLOT_RECORD[k], 32))
    return got == img and c and c["slot"] == k and c["len"] == t["len"] and c["crc"] == t["crc"]


def wait_confirmed(link, k, secs=150):
    """Until slot k is confirmed (the application does it after 60 s of
    healthy running on the slot's trial, or the slot after a download)."""
    t0 = time.time()
    while time.time() - t0 < secs * WAIT:
        try:
            st = B.status(link)
            if st["slots"][k]["confirmed"]:
                say(f"slot {'AB'[k]} confirmed ({time.time() - t0:.0f} s)")
                return
        except TimeoutError:
            pass
        link.sleep(3)
    raise Stop(f"slot {'AB'[k]} was not confirmed in time; run this tool again (it resumes)")


def run_install(link, s, files, args):
    i = s["install"]
    if i["variant"] == 0:
        raise Stop("the installer does not know this Seplos bootloader (another version or board): it "
                   "changed nothing. The pack runs the OpenSeplos installer as a normal firmware; flash the "
                   "normal OpenSeplos image or the Seplos firmware with UpdateBMS to leave it so")
    say(f"the Seplos bootloader: {VARIANTS[i['variant']]}")
    st = wait_ready(link)
    if st["slots"][1]["seq"] or (st["slots"][1]["fault"] not in (None, "no commit record")):
        raise Stop("slot B holds something: the install needs it empty (a pack with an older install?)")
    slot_a = open(files["slot_a"], "rb").read()
    if st["slots"][0]["usable"] and slot_matches(link, 0, slot_a):
        say("slot A holds the pack's bootloader already")
    else:
        say("writing slot A (the Rust bootloader; not in the boot path yet)")
        B.session(link, [slot_a], say=say)
    s0 = open(files["stage0"], "rb").read()
    say(f"installing stage 0 ({len(s0)} bytes) and switching the boot path")
    try:
        B.install(link, s0, say=say)
    except B.Failed as e:
        if B.s0_status(link)["error"] == 3:
            raise Stop("the install found a half-word in the bootloader's free flash that is neither empty nor "
                       "what it writes there: an earlier install was cut inside a write. Nothing was written now. "
                       "The pack starts as before (the Seplos path is untouched); it cannot take the OpenSeplos "
                       "bootloader without a page rewrite, which this tool does not do. To run OpenSeplos "
                       "without it: `flash` (the normal image). Please report it.")
        raise Stop(f"the install: {e}")
    mark(args.state_dir, "stage0-installed")


def flash_normal(link, files):
    flash_image(link, files["normal"])
    if not wait_app(link, 120, "OpenSeplos"):
        raise Stop("OpenSeplos does not answer after the download; run `recover`")


def install(link, args, files, state_dir):
    for rounds in range(8):
        s = detect(link)
        report(s)
        k = s["kind"]
        if k == "silent":
            raise Stop("nothing answers: check the wiring (RS485 A/B), the port, that the pack is on, "
                       "and that no other program uses the port")
        if k == "bootloader":
            raise Stop("only a bootloader answers: run `recover`")
        if k in ("c", "normal"):
            if s.get("status") and s["status"]["slots"][1]["seq"]:
                raise Stop("slot B holds something although stage 0 is not in the boot path: not a state "
                           "this tool knows")
            backup(link, state_dir, s)
            if not args.yes and not confirm("flash the installer image now?"):
                raise Stop("stopped before flashing")
            flash_image(link, files["installer"])
            if not wait_app(link, 120, "the installer"):
                raise Stop("the installer does not answer; run `recover`")
            continue
        if k == "installer":
            backup(link, state_dir, s)
            run_install(link, s, files, args)
            restart(link)
            continue
        if k == "installer-done":
            st = s["status"]
            if s["handover"] >> 8 != 0xB0:
                say("the installer has not been started through the Rust bootloader yet")
                restart(link)
                continue
            if not st["slots"][0]["confirmed"]:
                say("waiting until the installer confirms slot A (60 s of healthy running)")
                wait_confirmed(link, 0)
            flash_normal(link, files)
            continue
        if k == "installed":
            return finish(link, s, args, files, state_dir)
    raise Stop("no progress after several rounds; run `check` and look at the report")


def finish(link, s, args, files, state_dir):
    st = s["status"]
    manifest = json.load(open(files["manifest"])) if files.get("manifest") else {}
    want = manifest.get("build")
    pack_board = manifest.get("board")
    if pack_board and s.get("board") and s["board"] != pack_board:
        if not args.change_board:
            raise Stop(f"this pack is for the {pack_board} board, but the pack runs the OpenSeplos build for the "
                       f"{s['board']} board: use the installer pack for your board (the wrong build reads the "
                       "current 2x or 0.5x); --change-board if the board is a "
                       f"{pack_board} and its build is the wrong one")
        say(f"--change-board: the {s['board']} build is replaced by this pack's {pack_board} build")
    # The build id is the commit: the builds of one commit for two boards share it
    other_board = bool(pack_board and s.get("board") and s["board"] != pack_board)
    if s["handover"] >> 8 != 0xB0:
        say("OpenSeplos runs, but was not started by the Rust bootloader at this start")
    if (want and s["build"] != want or other_board) and not args.no_app_update:
        say(f"the Rust bootloader is installed already; the application is build {s['build']}, the pack's is "
            f"{want}: updating the application only")
        backup(link, state_dir, s)
        flash_normal(link, files)
        s = detect(link)
        report(s)
        st = s["status"]
        if pack_board and s.get("board") and s["board"] != pack_board:
            raise Stop(f"after the update the pack runs the {s['board']} build, not the pack's {pack_board}")
    elif want and s["build"] == want:
        say(f"the Rust bootloader is installed already and the application is the pack's (build {want}): nothing to install")
    if s["handover"] >> 8 != 0xB0:
        raise Stop("the pack did not report a start through the Rust bootloader (0xB01D); restart it and run "
                   "this tool again")
    say(f"verified: {handover_text(s['handover'])}")
    ok = compare_config(link, state_dir)
    if not args.skip_slot_b and not st["slots"][1]["usable"]:
        if not st["slots"][0]["confirmed"]:
            say("waiting until slot A is confirmed before writing slot B")
            wait_confirmed(link, 0)
        wait_ready(link)
        say("writing slot B (the second bootloader; stage 0 tries it once at the next start)")
        B.session(link, [open(files["slot_a"], "rb").read(), open(files["slot_b"], "rb").read()], say=say)
        restart(link)
        wait_confirmed(link, 1)
        s = detect(link)
        report(s)
    say("done: OpenSeplos runs through the Rust bootloader" + ("" if ok else " (see the configuration differences above)"))
    return 0 if ok else 1


def mark(state_dir, name):
    """A step this tool saw done (for `recover`'s choice of image)."""
    os.makedirs(state_dir, exist_ok=True)
    open(os.path.join(state_dir, name), "w").write(time.strftime("%Y-%m-%d %H:%M:%S\n"))


def recover(link, args, files, state_dir):
    """A pack in a bootloader's download mode: the image it needs. The
    installer image unless the install was done (the state directory says
    so, or --normal): a cut download of the normal image is then repeated."""
    if not bootloader_answers(link):
        if app_answers(link):
            raise Stop("a firmware answers: no recovery needed (run `check` or `install`)")
        raise Stop("no bootloader answers: switch the pack off and on, and run `recover` within a second "
                   "or two of switching it on (a pack with the Rust bootloader listens for 1 s after power-on)")
    done = os.path.exists(os.path.join(state_dir, "stage0-installed"))
    path = args.image or (files["normal"] if (done or args.normal) else files["installer"])
    say(f"a bootloader answers: flashing {os.path.basename(path)}")
    flash_image(link, path, enter=False)
    wait_app(link, 120, "the firmware")
    return 0


def confirm(q):
    try:
        return input(f"{q} [y/N] ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


class Args:
    def __init__(self, a):
        opt = lambda k, d=None: a[a.index(k) + 1] if k in a else d
        self.serial, self.tcp = opt("--serial"), opt("--tcp")
        self.baud = int(opt("--baud", "19200"))
        self.addr = int(opt("--addr", "0"), 0)
        self.dir, self.state_dir = opt("--dir"), opt("--state-dir", "openseplos-install-state")
        self.yes, self.skip_slot_b = "--yes" in a, "--skip-slot-b" in a
        self.no_app_update, self.normal = "--no-app-update" in a, "--normal" in a
        self.change_board = "--change-board" in a
        self.image = opt("--image")
        self.wait_scale = float(opt("--wait-scale", "1"))
        skip = {"--serial", "--tcp", "--baud", "--addr", "--dir", "--state-dir", "--wait-scale", "--image"}
        rest, it = [], iter(a)
        for x in it:
            if x in skip:
                next(it)
            elif not x.startswith("--"):
                rest.append(x)
        self.cmd = rest[0] if rest else "check"


def main():
    global WAIT
    args = Args(sys.argv[1:])
    if not (args.serial or args.tcp) or args.cmd not in ("check", "install", "recover", "flash"):
        sys.exit(__doc__)
    WAIT = args.wait_scale
    B.ADDR = args.addr
    try:
        d, files = find_pack(args.dir)
        say(f"pack: {os.path.abspath(d)}")
        link = Serial(args.serial, args.baud) if args.serial else Tcp(int(args.tcp))
        if args.cmd == "check":
            s = detect(link)
            report(s)
            plan = {"c": "save the config, flash the installer, install, flash OpenSeplos, slot B",
                    "normal": "save the config, flash the installer, install, flash OpenSeplos, slot B",
                    "installer": "install (slot A, stage 0), restart, flash OpenSeplos, slot B",
                    "installer-done": "flash OpenSeplos, slot B",
                    "installed": "nothing to install; update the application if it is not the pack's; slot B if empty",
                    "bootloader": "recover: flash an image through the bootloader",
                    "silent": "nothing: no answer"}[s["kind"]]
            if s["kind"] == "installed":
                want = json.load(open(files["manifest"])).get("build") if files.get("manifest") else None
                plan = ("nothing to install; " + ("the application is the pack's" if s["build"] == want else
                        f"update the application only (build {s['build']} -> {want})")
                        + ("" if s["status"]["slots"][1]["usable"] else "; write slot B"))
            say(f"`install` would: {plan}")
            if s.get("install", {}).get("variant") == 0:
                say("  but the installer does not know this Seplos bootloader: it would stop there")
            return 0
        if args.cmd == "recover":
            return recover(link, args, files, args.state_dir)
        if args.cmd == "flash":
            path = args.image or files["normal"]
            if wait_app(link, 10, "the firmware"):
                backup(link, args.state_dir, detect(link))
                flash_image(link, path, enter=True)
            elif bootloader_answers(link):
                flash_image(link, path, enter=False)
            else:
                raise Stop("nothing answers")
            return 0 if wait_app(link, 120, "the firmware") else 1
        rc = install(link, args, files, args.state_dir)
        mark(args.state_dir, "stage0-installed")
        return rc
    except Stop as e:
        say(f"STOPPED: {e}")
        return 1
    except (B.Failed, B.Exc) as e:
        say(f"STOPPED: {e}")
        return 1
    except (TimeoutError, OSError) as e:
        say(f"STOPPED: the pack stopped answering ({e}). Run `check` to see where it is; `install` resumes")
        return 1


if __name__ == "__main__":
    sys.exit(main())
