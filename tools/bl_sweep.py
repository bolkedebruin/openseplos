#!/usr/bin/env python3
"""A power cut (or a reset) at selected flash operations of a bootloader
slot update through the running firmware (src/platform/bl_update/), in the
emulator (seplos_emu via emu_bridge, UART4 on TCP; this script plays the PC
with tools/blupdate.py).

  bl_sweep.py APP_ELF OUT START_FLASH SLOT_A.bin SLOT_B.bin
              [--target B] [--old-seq 1] [--kind power|reset] [--stride K]
              [-j N] [--timing typ|max] [--resend-every K] [--port P]

START_FLASH: a whole flash (tools/osbl/osbl.py flash --marker osbl: stage 0,
the old slot committed, the application). prep: it booted once (stage 0
starts the old slot, which confirms). ref: the update with --flash-log, its
operations from the target's record-page erase on. Each cut run: prep,
the update with a cut at operation N (power: the board off, then on again;
reset: a system reset after the operation), then the verdict: the slot
stage 0 started after the cut (the emulator's VTOR lines), the application
started, the firmware's status, and the flash file judged as stage 0 does
(blupdate.slot_state/select): the old slot or (only after the commit
record's last half-word) the new one, never neither; pages 0-3, the other
slot, its commit record and everything from 0x08008000 unchanged. Every
K-th run also sends the update again from there (it must succeed).
Selection: every erase, the first and last half-word of each run of
programs, every record-page operation, the last 40, every K-th.
"""
import argparse, concurrent.futures as cf, json, os, queue, re, shutil, socket, subprocess, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blupdate as B

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EMU = os.environ.get("SEPLOS_EMU_DIR", os.path.join(REPO, "emulator"))
BRIDGE = os.path.join(EMU, "bridge", "emu_bridge.py")
UNICORN = os.environ.get("LIBUNICORN_PATH", os.path.join(EMU, "engine", "build", "lib"))
BL = os.path.join(REPO, "firmware", "seplos_bootloader.bin")
FB = 0x08000000
PORTS = queue.Queue()


class Link(B.Tcp):
    def __init__(self, s):
        self.s = s
        s.settimeout(0.01)

    def read(self, n, timeout):
        buf, end = b"", time.time() + timeout
        while len(buf) < n and time.time() < end:
            try:
                d = self.s.recv(n - len(buf))
                if not d:
                    raise ConnectionError("closed")
                buf += d
            except socket.timeout:
                pass
        return buf

    say = staticmethod(lambda *a: None)


class Emu:
    def __init__(self, elf, out, port, flash, extra, tag):
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(1)
        env = dict(os.environ, LIBUNICORN_PATH=UNICORN)
        self.log = open(os.path.join(out, f"{tag}.log"), "a")
        cmd = ["uv", "run", "--no-sync", BRIDGE, elf, "--bridge", f"127.0.0.1:{port}", "--uart", "uart4",
               "--eeprom", os.path.join(out, "eeprom.bin"), "--seplos-bootloader", BL,
               "--flash-file", flash] + extra
        self.log.write("CMD " + " ".join(cmd) + "\n")
        self.log.flush()
        self.proc = subprocess.Popen(cmd, cwd=EMU, env=env, stdout=self.log, stderr=subprocess.STDOUT)
        self.link = None

    def accept(self, wall=120):
        self.srv.settimeout(0.5)
        t0 = time.time()
        while time.time() - t0 < wall:
            try:
                s, _ = self.srv.accept()
                self.link = Link(s)
                return self.link
            except socket.timeout:
                if self.proc.poll() is not None:
                    return None
        return None

    def wait_ready(self, wall=240):
        t0 = time.time()
        while time.time() - t0 < wall:
            try:
                st = B.status(self.link)
                if st["live"] == 0:
                    return st
            except (TimeoutError, ConnectionError, OSError):
                if self.proc.poll() is not None:
                    return None
            time.sleep(0.5)
        return None

    def stop(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.srv.close()
        return self.proc.returncode


def file_reader(data):
    return lambda a, n: data[a - FB:a - FB + n]


def regions_same(a, b, target):
    """The regions an update of `target` must not touch, compared."""
    other = {"A": (0x08004800, 0x08007000, 0x08007800, 0x08008000), "B": (0x08002000, 0x08004800, 0x08007000, 0x08007800)}[target]
    keep = [(0x08000000, 0x08002000), (other[0], other[1]), (other[2], other[3]), (0x08008000, 0x08040000)]
    # The other slot's record page: its trial/confirm marks are written by
    # the boot after the cut; compare only the commit record there.
    out = []
    for lo, hi in keep:
        if lo == other[2]:
            hi = lo + 0x20
        if a[lo - FB:hi - FB] != b[lo - FB:hi - FB]:
            out.append(f"{lo:08X}")
    return out


def prep_and_ref(a):
    out = a.out
    prep = os.path.join(out, "prep.bin")
    if not os.path.exists(prep):
        f = os.path.join(out, "prep_work.bin")
        shutil.copy(a.start_flash, f)
        e = Emu(a.elf, out, a.port, f, a.extra, "prep")
        e.accept()
        st = e.wait_ready()
        print("prep:", B.describe(B.status(e.link)).splitlines()[1:4])
        e.stop()
        shutil.copy(f, prep)
    ref = os.path.join(out, "ref.ops")
    if not os.path.exists(ref):
        f = os.path.join(out, "ref.bin")
        shutil.copy(prep, f)
        e = Emu(a.elf, out, a.port, f, a.extra + ["--flash-log", ref], "ref")
        e.accept()
        e.wait_ready()
        B.session(e.link, a.images)
        st = B.status(e.link)
        e.stop()
        print(f"ref: after the update stage 0 starts {st['active']} (1 A, 2 B), sequence {st['seq']}")
    ops, on = [], False
    for line in open(ref):
        if line.startswith("#") or not line.strip():
            continue
        n, t, kind, addr, val = line.split()
        addr = int(addr, 16)
        on = on or (kind == "erase" and addr == a.record)
        if on and 0x08002000 <= addr < 0x08008000:
            ops.append((int(n), kind, addr))
    return open(prep, "rb").read(), ops


def select(ops, stride):
    chosen = set()
    for i, (n, kind, addr) in enumerate(ops):
        prev = ops[i - 1] if i else None
        nxt = ops[i + 1] if i + 1 < len(ops) else None
        if kind == "erase" or addr >= 0x08007000 or i >= len(ops) - 40:
            chosen.add(n)
        elif not (prev and prev[1] == "program" and prev[2] + 2 == addr):
            chosen.add(n)
        elif not (nxt and nxt[1] == "program" and addr + 2 == nxt[2]):
            chosen.add(n)
        elif i % stride == 0:
            chosen.add(n)
    return sorted(chosen)


def one(a, prep, n, k, last_op):
    out = os.path.join(a.out, f"cut{n}")
    os.makedirs(out, exist_ok=True)
    f = os.path.join(out, "flash.bin")
    open(f, "wb").write(prep)
    port = PORTS.get()
    r = {"n": n, "kind": a.kind}
    e = Emu(a.elf, out, port, f, a.extra + ["--flash-cut", f"{n}:{a.kind}:rand", "--flash-cut-seed", str(n)], "run")
    try:
        e.accept()
        e.wait_ready()
        try:
            B.session(e.link, a.images)
            r["session"] = "completed"
        except (B.Failed, TimeoutError, ConnectionError, OSError, B.Exc) as x:
            r["session"] = f"{type(x).__name__}: {x}"[:120]
        if a.kind == "power":
            try:
                rc = e.proc.wait(60) if e.proc.poll() is None else e.proc.returncode
            except subprocess.TimeoutExpired:
                rc = "no cut"
            r["exit"] = rc
            e.stop()
            e = Emu(a.elf, out, port, f, a.extra, "back")
            e.accept()
        else:
            e.accept()
        st = e.wait_ready()
        if st is None:
            r["firmware"] = "NOT READY"
        else:
            r["firmware"] = {"active": st["active"], "seq": st["seq"]}
            if a.resend_every and k % a.resend_every == 0:
                try:
                    B.session(e.link, a.images)
                    r["resend"] = "ok"
                except Exception as x:
                    r["resend"] = f"FAILED {x}"
    finally:
        e.stop()
        PORTS.put(port)
    data = open(f, "rb").read()
    logs = "".join(open(os.path.join(out, x)).read() for x in ("run.log", "back.log") if os.path.exists(os.path.join(out, x)))
    cut_at = logs.find("FLASH CUT")
    after = logs[cut_at:] if cut_at >= 0 else ""
    slots = re.findall(r"VTOR <- 0x(08002000|08004800)", after)
    r["started"] = {"08002000": "A", "08004800": "B"}.get(slots[-1]) if slots else None
    r["app"] = "VTOR <- 0x08008000" in after
    rf = file_reader(data)
    sts = [B.slot_state(rf, k) for k in (0, 1)]
    ch = B.select(*sts)
    r["chosen"] = None if ch is None else [B.NAMES[ch], sts[ch]["seq"]]
    if "resend" not in r:
        r["changed"] = regions_same(prep, data, a.target)
    if "resend" in r and isinstance(r.get("firmware"), dict):
        # The verdict of the cut: what the firmware saw before the re-send.
        ch = r["firmware"]["active"] - 1 if r["firmware"]["active"] else None
        r["chosen"] = None if ch is None else [B.NAMES[ch], None]
        sts = [{"seq": a.old_seq if k != a.target_idx else a.new_seq} for k in (0, 1)]
    new_ok = ch == a.target_idx and sts[ch]["seq"] == a.new_seq
    old_ok = ch == 1 - a.target_idx and sts[ch]["seq"] == a.old_seq
    ok = (new_ok or old_ok) and not r.get("changed") and r.get("firmware") not in (None, "NOT READY")
    ok = ok and r["app"] and r["started"] == (r["chosen"][0] if r["chosen"] else None)
    if ok and new_ok and n < last_op - (1 if a.kind == "reset" else 0):
        ok = False
        r["early_new"] = True
    if r.get("resend", "ok") != "ok":
        ok = False
    r["ok"] = ok
    if ok:
        shutil.rmtree(out, ignore_errors=True)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("elf")
    ap.add_argument("out")
    ap.add_argument("start_flash", help="flash file: stage 0 + the old slot + the app (osbl.py flash)")
    ap.add_argument("images", nargs="+")
    ap.add_argument("--target", default="B", choices=["A", "B"])
    ap.add_argument("--old-seq", type=int, default=1)
    ap.add_argument("--kind", default="power", choices=["power", "reset"])
    ap.add_argument("--stride", type=int, default=50)
    ap.add_argument("-j", "--jobs", type=int, default=4)
    ap.add_argument("--timing", default=None)
    ap.add_argument("--resend-every", type=int, default=0)
    ap.add_argument("--port", type=int, default=9800)
    ap.add_argument("--only", default=None, help="comma-separated op numbers")
    a = ap.parse_args()
    a.elf, a.out = os.path.abspath(a.elf), os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    a.start_flash = os.path.abspath(a.start_flash)
    a.images = [open(p, "rb").read() for p in a.images]
    a.target_idx = {"A": 0, "B": 1}[a.target]
    a.record = {"A": 0x08007000, "B": 0x08007800}[a.target]
    a.new_seq = a.old_seq + 1
    for k in range(a.jobs):
        PORTS.put(a.port + 10 + k)
    a.extra = ["--flash-timing", a.timing] if a.timing else []
    prep, ops = prep_and_ref(a)
    sel = [int(x) for x in a.only.split(",")] if a.only else select(ops, a.stride)
    last_op = ops[-1][0]
    print(f"{len(ops)} operations of the update (n {ops[0][0]}..{last_op}), {len(sel)} cuts", flush=True)
    res = []
    with cf.ThreadPoolExecutor(a.jobs) as pool:
        futs = {pool.submit(one, a, prep, n, k, last_op): n for k, n in enumerate(sel)}
        for fu in cf.as_completed(futs):
            r = fu.result()
            res.append(r)
            if not r["ok"]:
                print("BAD", json.dumps(r), flush=True)
    res.sort(key=lambda r: r["n"])
    with open(os.path.join(a.out, f"sweep_{a.kind}.jsonl"), "w") as f:
        for r in res:
            f.write(json.dumps(r) + "\n")
    summary = {}
    for r in res:
        key = (r["ok"], tuple(r["chosen"]) if r["chosen"] else None, r.get("started"), r.get("app"))
        summary[key] = summary.get(key, 0) + 1
    for k, v in sorted(summary.items(), key=str):
        print(f"{v:5d}  ok={k[0]} stage0's choice={k[1]} started={k[2]} app={k[3]}")
    news = [r["n"] for r in res if r["chosen"] and r["chosen"][0] == a.target]
    print(f"new slot after cuts at: {news[:10]}{' ...' if len(news) > 10 else ''}; last op {last_op}")


if __name__ == "__main__":
    main()
