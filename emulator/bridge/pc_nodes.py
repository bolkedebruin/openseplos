"""PC tools as nodes on the hub's RS485 bus, on bus time: batlog, a
BMS-Studio-like read burst, an UpdateBMS session (fake_updater.py's own
code). Each reports its success rate and latencies, so a bank protocol that
disturbs the PC port shows up as failures.

The tools are written as the real ones are, blocking: send, read with a
timeout, sleep. `SimLink` runs such code in a thread of its own, strictly
alternating with the hub, with a clock that is bus time: the hub hands it
what its receiver heard and lets it run up to the end of the quantum; the
thread runs until it blocks on a time beyond that (a read whose data has
not come, a sleep). Nothing depends on wall time, so a run repeats.

The PC's adapter (`SimLink(usb_latency_ms=...)`): what the bus delivers
reaches the program in chunks, as an FT232R sends them over USB: when 62
bytes are buffered or the latency timer (16 ms by default in Linux's
ftdi_sio, the batlog host) runs out after the first byte of a chunk. What
the program writes goes on the wire at once, back to back at its baud.
Its transceiver: automatic direction, no echo (it does not hear itself).

The node interface (rs485_bus / can_hub):
    node.name, node.baud (now), node.echo
    node.deliver(t_ns, data)     bytes its receiver got (t: the last byte's end)
    node.advance(T0, T1) -> [(t_ns, data, baud), ...]   its transfers in [T0, T1)
    node.report() -> dict
"""

import os
import threading

import fake_updater


def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return bytes([c & 0xFF, c >> 8])


def rd(addr, fc, reg, n):
    f = bytes([addr, fc, reg >> 8, reg & 0xFF, n >> 8, n & 0xFF])
    return f + crc16(f)


def reply_len(fc, n):
    """Modbus RTU reply length for a read (None: not known, e.g. the
    history command 0x1600, whose count field is a command)."""
    if fc in (1, 2):
        return 5 + (n + 7) // 8
    if fc in (3, 4):
        return 5 + 2 * n if n <= 125 else None
    return 8


class Stopped(Exception):
    """The hub ended the run (or killed the node)."""


# --------------------------------------------------------------- the link ---

class SimLink:
    """A PC tool's serial port on the RS485 bus, its code in a thread on bus
    time (module docs). The tool's code uses: time(), sleep(s), sendall(b),
    recv(timeout) (any bytes, as a socket), read(n, timeout) (as pyserial),
    reset_input(), set_baud(b), say(msg)."""

    def __init__(self, name, fn, baud=19200, start_ns=0, usb_latency_ms=16.0, echo=False):
        self.name, self.baud, self.echo = name, baud, echo
        self.fn = fn
        self.now = start_ns
        self.lat = int(usb_latency_ms * 1e6)
        self.rx = []                # [(visible_at, bytes)] not read yet
        self._chunk = None          # [start, bytes] in the adapter, not sent over USB yet
        self.tx = []                # [(t, bytes, baud)] for the hub
        self.lines = []             # the tool's messages, with bus times
        self.result = None          # "ok", or why it ended
        self.done = False
        self._wait = (start_ns, False)  # (until_ns, wants_data): it starts at start_ns
        self._go = threading.Semaphore(0)
        self._back = threading.Semaphore(0)
        self._stop = False
        self._new = False           # data arrived since the tool last blocked
        self._th = threading.Thread(target=self._main, daemon=True, name=f"pc-{name}")
        self._th.start()            # it waits for its first turn (advance)

    # -- the tool's side (its thread) ---------------------------------------
    def _main(self):
        self._go.acquire()
        try:
            if self._stop:
                raise Stopped()
            fake_updater.clock.src = self
            self.result = self.fn(self) or "ok"
        except Stopped:
            self.result = self.result or "stopped"
        except SystemExit as e:
            self.result = f"exit: {e.code}"
            self.say(f"ended: {e.code}")
        except Exception as e:      # a tool's bug: end the node, keep the run
            self.result = f"error: {type(e).__name__}: {e}"
            self.say(self.result)
        self.done = True
        self._wait = None
        self._back.release()

    def _block(self, until, wants_data):
        self._wait = (until, wants_data)
        self._new = False
        self._back.release()
        self._go.acquire()
        if self._stop:
            raise Stopped()

    def time(self):
        return self.now / 1e9

    def sleep(self, s):
        self._block(self.now + max(0, int(s * 1e9)), False)

    def say(self, *msg):
        self.lines.append((self.now, " ".join(str(m) for m in msg)))

    def _visible(self):
        return [r for r in self.rx if r[0] <= self.now]

    def _take(self, n=None):
        out = b""
        while self.rx and self.rx[0][0] <= self.now and (n is None or len(out) < n):
            t, d = self.rx[0]
            k = len(d) if n is None else min(len(d), n - len(out))
            out += d[:k]
            if k == len(d):
                self.rx.pop(0)
            else:
                self.rx[0] = (t, d[k:])
        return out

    def recv(self, timeout):
        """What has arrived, waiting up to `timeout` s for something; None
        when nothing came."""
        end = self.now + int(timeout * 1e9)
        while not self._visible():
            if self.now >= end:
                return None
            self._block(end, True)
        return self._take()

    def read(self, n, timeout):
        """Up to n bytes: returns when n have arrived or `timeout` s passed
        (pyserial's read with a timeout)."""
        end = self.now + int(timeout * 1e9)
        while sum(len(d) for _, d in self._visible()) < n and self.now < end:
            self._block(end, True)
        return self._take(n)

    def reset_input(self):
        """pyserial's reset_input_buffer: what reached the host is dropped;
        bytes still in the adapter's chip come later."""
        self.rx = [r for r in self.rx if r[0] > self.now]

    def sendall(self, b):
        self.tx.append((self.now, bytes(b), self.baud))

    def set_baud(self, baud):
        if baud != self.baud:
            self.say(f"baud {baud}")
        self.baud = baud

    def close(self):
        pass

    # -- the hub's side --------------------------------------------------------
    def deliver(self, t, data):
        """Bytes the receiver got by bus time t (the end of the last one);
        the adapter passes them on in USB chunks."""
        if not data:
            return
        self._new = True
        if self.lat <= 0:
            self.rx.append((t, bytes(data)))
            return
        for b in data:
            if self._chunk is not None and self._chunk[0] + self.lat <= t:
                self.rx.append((self._chunk[0] + self.lat, bytes(self._chunk[1])))
                self._chunk = None
            if self._chunk is None:
                self._chunk = [t, bytearray()]
            self._chunk[1].append(b)
            if len(self._chunk[1]) >= 62:
                self.rx.append((t, bytes(self._chunk[1])))
                self._chunk = None

    def _flush_chunk(self, upto):
        c = self._chunk
        if c is not None and c[0] + self.lat <= upto:
            self.rx.append((c[0] + self.lat, bytes(c[1])))
            self._chunk = None
            self._new = True

    def _next_wake(self):
        if self.done or self._wait is None:
            return None
        until, wants = self._wait
        if wants:
            # Only data that came after it blocked wakes it (what it saw
            # was not enough): now, or when that data becomes visible.
            cand = [t for t, _ in self.rx if t > self.now]
            if self._new and any(t <= self.now for t, _ in self.rx):
                cand.append(self.now)
            if self._chunk is not None:
                cand.append(self._chunk[0] + self.lat)
            if cand:
                return max(self.now, min(min(cand), until))
        return max(self.now, until)

    def advance(self, T0, T1):
        """Runs the tool up to T1; returns its transfers [(t, bytes, baud)]."""
        while True:
            w = self._next_wake()
            if w is None or w >= T1:
                break
            self.now = max(self.now, w)
            self._flush_chunk(self.now)
            self._go.release()
            self._back.acquire()
        self.now = max(self.now, T0)
        tx, self.tx = self.tx, []
        return tx

    def stop(self):
        if not self.done:
            self._stop = True
            self._go.release()
            self._back.acquire()


# ------------------------------------------------------------ statistics ---

class Stats:
    """Requests and their outcomes: ok, exception, timeout (nothing or too
    little before the timeout), bad (a complete reply with a wrong CRC,
    address or function: garbage, or another node's answer)."""

    def __init__(self):
        self.rows = []

    def add(self, t, label, q, r, status, lat_ns=None):
        self.rows.append({"t": t, "req": label, "status": status, "q": q.hex(), "r": r.hex(),
                          "lat_ms": None if lat_ns is None else round(lat_ns / 1e6, 3)})

    def summary(self):
        n = len(self.rows)
        by = {}
        for r in self.rows:
            by[r["status"]] = by.get(r["status"], 0) + 1
        lats = sorted(r["lat_ms"] for r in self.rows if r["status"] == "ok" and r["lat_ms"] is not None)

        def pct(p):
            return lats[min(len(lats) - 1, int(p * len(lats)))] if lats else None
        return {"requests": n, "by_status": by,
                "success": round(by.get("ok", 0) / n, 4) if n else None,
                "lat_ms": {"p50": pct(0.5), "p95": pct(0.95), "max": lats[-1] if lats else None}}


def classify(q, r, want):
    """A Modbus reply against its request."""
    if len(r) >= 5 and r[0] == q[0] and r[1] == q[1] | 0x80 and crc16(r[:3]) == r[3:5]:
        return "exception"
    if want is not None and len(r) < want:
        return "timeout" if not r else "short"
    if len(r) >= 5 and r[0] == q[0] and r[1] == q[1] and crc16(r[:-2]) == r[-2:]:
        return "ok"
    return "bad"


# ----------------------------------------------------------------- batlog ---

# tools/batlog/batlog.py: POLL every POLL_S, SLOW at start and
# hourly, OPENSEPLOS at start and every OS_S; each request after
# reset_input_buffer, the reply read with a 0.05 s pyserial timeout until
# its length (or an exception) or 0.5 s; 20 ms between requests. Several
# packs (BMS_ADDR "1-4"), main 4ed6bfa: each cycle the first pack
# and one of the others in turn, PACK_GAP_S apart (0.05 s since main
# 35863a5: under the bank's 100 ms hold; 0.2 s before), the slow and
# OpenSeplos reads per pack ("rounds", the default); mode "all": every pack
# every cycle (bank-modbus's earlier batlog).
BATLOG_POLL = [(4, 0x1000, 18), (4, 0x1100, 26), (1, 0x1200, 144)]
BATLOG_SLOW = [(4, 0x1700, 51), (4, 0x1300, 106), (1, 0x1400, 80)]
BATLOG_OPENSEPLOS = [(4, 0xA000, 6), (4, 0xA100, 0x50), (4, 0xA150, 0x10)]


def addresses(spec):
    """'0', '1-4', '1+2+5' -> [addresses] (batlog's BMS_ADDR; '+' for ',')."""
    out = []
    for part in str(spec).replace("+", ",").split(","):
        lo, _, hi = part.strip().partition("-")
        out += range(int(lo, 0), int(hi or lo, 0) + 1)
    return out


PACK_GAP_S = 0.05      # main 35863a5


def batlog(addr=0, poll_s=1.0, os_s=60.0, timeout_s=0.5, gap_s=0.02, slow=True, openseplos=True,
           stats=None, mode="rounds", pack_gap_s=PACK_GAP_S):
    stats = stats if stats is not None else Stats()
    addrs = addresses(addr)

    def round_addrs(k):
        if mode == "all":
            return addrs
        rest = addrs[1:]
        return [addrs[0]] + ([rest[k % len(rest)]] if rest else [])

    def run(link):
        next_slow, next_os, k = {}, {}, 0
        while True:
            t0 = link.time()
            here = round_addrs(k)
            k += 1
            for i, a in enumerate(here):
                reqs = list(BATLOG_POLL)
                if slow and t0 >= next_slow.get(a, 0.0):
                    reqs += BATLOG_SLOW
                    next_slow[a] = t0 + 3600
                if openseplos and t0 >= next_os.get(a, 0.0):
                    reqs += BATLOG_OPENSEPLOS
                    next_os[a] = t0 + os_s
                if i and mode != "all":
                    link.sleep(pack_gap_s)
                for fc, reg, n in reqs:
                    q = rd(a, fc, reg, n)
                    link.reset_input()
                    tq = link.now
                    link.sendall(q)
                    want, buf = reply_len(fc, n), b""
                    while len(buf) < want and link.now - tq < timeout_s * 1e9:
                        buf += link.read(want - len(buf), 0.05)
                        if len(buf) >= 5 and buf[1] & 0x80:
                            break
                    st = classify(q, buf, want)
                    stats.add(tq, f"@{a} FC{fc:02d} 0x{reg:04X} n={n}" if len(addrs) > 1 else
                              f"FC{fc:02d} 0x{reg:04X} n={n}", q, buf, st,
                              link.now - tq if st in ("ok", "exception") else None)
                    link.sleep(gap_s)
            link.sleep(max(0.0, poll_s - (link.time() - t0)))
    run.stats = stats
    return run


# ------------------------------------------------------------ BMS-Studio ---

# tools/app_parity.py READS (DevBMSStudio's link-up, polling,
# parameter and settings reads), without the 186 single-register refreshes.
STUDIO_READS = [
    ("identity 0x1700", 4, 0x1700, 51), ("cell count 0x1301", 4, 0x1301, 1),
    ("PIA 0x1000", 4, 0x1000, 18), ("PIB 0x1100", 4, 0x1100, 26), ("PIC 0x1200", 1, 0x1200, 144),
    ("SPA 0x1300", 4, 0x1300, 106), ("SFA 0x1400", 1, 0x1400, 80),
    ("part model 0x170A", 4, 0x170A, 10), ("BMS-SN 0x1715", 4, 0x1715, 15),
    ("PACK-SN 0x1724", 4, 0x1724, 15), ("PCS info 0x1800", 4, 0x1800, 35),
    ("clock 0x1500", 4, 0x1500, 4),
]


def studio(addrs=(0,), timeout_s=0.5, gap_s=0.05, period_s=None, scan=False, stats=None):
    """A read burst per address (STUDIO_READS); with `scan` first the link-up
    scan of addresses 0..9 (FC04 0x1700); `period_s`: the burst again
    every that many seconds (None: once)."""
    stats = stats if stats is not None else Stats()

    def xfer(link, label, q, want):
        link.reset_input()
        tq = link.now
        link.sendall(q)
        buf, end = b"", tq + int(timeout_s * 1e9)
        while link.now < end:
            d = link.recv((end - link.now) / 1e9)
            if d:
                buf += d
            if len(buf) >= 5 and buf[1] & 0x80:
                break
            if want is not None and len(buf) >= want:
                break
        st = classify(q, buf, want)
        stats.add(tq, label, q, buf, st, link.now - tq if st in ("ok", "exception") else None)
        link.sleep(gap_s)
        return st

    def run(link):
        found = list(addrs)
        if scan:
            found = [a for a in range(10)
                     if xfer(link, f"@{a} scan 0x1700", rd(a, 4, 0x1700, 51), reply_len(4, 51)) == "ok"]
            link.say(f"scan: packs at {found}")
        while True:
            t0 = link.time()
            for a in found:
                for label, fc, reg, n in STUDIO_READS:
                    xfer(link, f"@{a} {label}", rd(a, fc, reg, n), reply_len(fc, n))
            if period_s is None:
                return "ok"
            link.sleep(max(0.0, period_s - (link.time() - t0)))
    run.stats = stats
    return run


# ---------------------------------------------------------------- updater ---

def updater(image, app_baud=19200, boot_baud=19200, addr=0, verify=True, phases=None, quiet=False,
            rfl_window=2.0):
    """An UpdateBMS session on the bus: fake_updater.session (0x1519 at the
    application's baud, the bootloader at boot_baud, WFE/WFD/WFG, then the
    new application's 0x1700 at the application's baud)."""
    phases = phases if phases is not None else []

    def run(link):
        ok = fake_updater.session(link, image, app_baud=app_baud, boot_baud=boot_baud, addr=addr,
                                  verify=verify, phases=phases, quiet=quiet, rfl_window=rfl_window)
        return "ok" if ok else "verify failed"
    run.phases = phases
    return run


# --------------------------------------------------------------- blupdate ---

def _blupdate_module():
    """tools/blupdate.py, from the directory in BLUPDATE_TOOLS (default: the
    repo's tools/, three levels above this file), loaded as its own module."""
    import importlib.util
    d = os.environ.get("BLUPDATE_TOOLS") or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "tools")
    if not os.path.exists(os.path.join(d, "blupdate.py")):
        raise SystemExit("blupdate: set BLUPDATE_TOOLS to the tools/ directory that holds blupdate.py")
    spec = importlib.util.spec_from_file_location("blupdate", os.path.join(d, "blupdate.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def blupdate(images, addr=0, chunk=240, delay_s=0.0, wait_s=60.0):
    """The Rust bootloader's inactive slot written through the running
    OpenSeplos (bl-channel, tools/blupdate.py session(): status, unlock,
    the chunks, commit, the write's progress, the read-back), after delay_s
    (the firmware's start-up: its preconditions clear a few seconds after
    a start). The result is "ok" or "failed: <the tool's reason>"."""
    def run(link):
        mod = _blupdate_module()
        mod.ADDR = addr
        data = [open(f, "rb").read() for f in images]
        if delay_s:
            link.sleep(delay_s)
        try:
            slot = mod.session(link, data, chunk=chunk, say=link.say, wait_s=wait_s)
        except mod.Failed as e:
            link.say(f"failed: {e}")
            return f"failed: {e}"
        link.say(f"slot {mod.NAMES.get(slot, slot)} written and verified")
        return "ok"
    return run


# --------------------------------------------------------------- the node ---

class PcNode:
    """A SimLink as a bus node, with its tool's statistics."""
    kind = "pc"

    def __init__(self, name, tool, baud=19200, start_ns=0, usb_latency_ms=16.0, what=""):
        self.name, self.what = name, what
        self.tool = tool
        self.link = SimLink(name, tool, baud=baud, start_ns=start_ns, usb_latency_ms=usb_latency_ms)

    @property
    def baud(self):
        return self.link.baud

    @property
    def echo(self):
        return self.link.echo

    def deliver(self, t, data):
        self.link.deliver(t, data)

    def advance(self, T0, T1):
        return self.link.advance(T0, T1)

    def stop(self):
        self.link.stop()

    def report(self):
        r = {"what": self.what, "result": self.link.result,
             "log": [[round(t / 1e6, 3), m] for t, m in self.link.lines[-200:]]}
        st = getattr(self.tool, "stats", None)
        if st is not None:
            r.update(st.summary())
            r["failures"] = [x for x in st.rows if x["status"] != "ok"][:50]
            r["all"] = [[round(x["t"] / 1e6, 1), x["req"], x["status"], x["lat_ms"]] for x in st.rows]
        ph = getattr(self.tool, "phases", None)
        if ph is not None:
            r["phases"] = ph
        return r


def spec_bauds(spec):
    """The bauds a tool spec will use on the bus (for the hub's quantum)."""
    kind, _, rest = spec.partition(":")
    kv = dict(x.split("=", 1) for x in rest.split(",") if "=" in x)
    out = {int(kv.get("baud", 19200))}
    if kind == "updater":
        out |= {int(kv.get("app_baud", kv.get("baud", 19200))), int(kv.get("boot_baud", 19200))}
    return out


def make(spec, start_ns=0, image=None):
    """A node from a spec "KIND[:k=v,...]": batlog[:addr=0|1-4|1+2,baud=19200,poll=1,mode=rounds|all,
    pack_gap=0.05],
    studio[:addrs=0+1,baud=..,period=..,scan=1], updater[:app_baud=115200,addr=0,verify=1,
    quiet=1 (the bank-quiet broadcast first),image=FILE,rfl_window=2 (RFL only that long
    after the echo; single_pack=1: no limit)], blupdate[:images=F1+F2,addr=0,chunk=240,
    delay=S,wait=60,baud=..] (BLUPDATE_TOOLS: the tools/ directory with blupdate.py)."""
    kind, _, rest = spec.partition(":")
    kv = dict(x.split("=", 1) for x in rest.split(",") if x)
    baud = int(kv.pop("baud", 19200))
    usb = float(kv.pop("usb_ms", 16))
    name = kv.pop("name", kind)
    if kind == "batlog":
        tool = batlog(addr=kv.get("addr", "0"), poll_s=float(kv.get("poll", 1.0)), mode=kv.get("mode", "rounds"),
                      pack_gap_s=float(kv.get("pack_gap", PACK_GAP_S)),
                      slow=kv.get("slow", "1") == "1", openseplos=kv.get("os", "1") == "1")
    elif kind == "studio":
        tool = studio(addrs=[int(a, 0) for a in kv.get("addrs", "0").split("+")],
                      period_s=float(kv["period"]) if "period" in kv else None,
                      scan=kv.get("scan", "0") == "1", timeout_s=float(kv.get("timeout", 0.5)))
    elif kind == "updater":
        app = int(kv.get("app_baud", baud))
        tool = updater(kv.get("image", image), app_baud=app, boot_baud=int(kv.get("boot_baud", 19200)),
                       addr=int(kv.get("addr", "0"), 0), verify=kv.get("verify", "1") == "1",
                       quiet=kv.get("quiet", "0") == "1",
                       rfl_window=None if kv.get("single_pack", "0") == "1" else float(kv.get("rfl_window", 2.0)))
        baud = app
    elif kind == "blupdate":
        tool = blupdate([f for f in kv.get("images", "").split("+") if f], addr=int(kv.get("addr", "0"), 0),
                        chunk=int(kv.get("chunk", 240)), delay_s=float(kv.get("delay", 0)),
                        wait_s=float(kv.get("wait", 60)))
    else:
        raise ValueError(f"unknown PC tool {kind!r}")
    return PcNode(name, tool, baud=baud, start_ns=start_ns, usb_latency_ms=usb, what=spec)


