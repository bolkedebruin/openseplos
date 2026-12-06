#!/usr/bin/env python3
"""A power cut at every flash operation of a scenario: what boots after it.

  flash_sweep.py --out DIR [options] -- <can_scenario arguments>

1. The reference: the scenario once, with the node's flash in a flash file
   and every flash operation logged (seplos_emu --flash-file, --flash-log:
   operation n since power-on, guest ns, erase/program, address, value).
2. For each selected operation n: the same scenario from the same start
   (a new flash file, created from the image), with a cut at operation n
   (seplos_emu --flash-cut n:KIND:POINT, the seed n: the same run gives the
   same partial erase or program), the board powered on again POWER_BACK
   ms later (can_scenario --power-back), run until AFTER ms past the cut.
   The runs are deterministic (lock-step on guest time), so a run is the
   reference up to its cut.
3. The verdict of each run, from the node's log after the cut: the flash
   regions entered after each start (seplos_emu --trace-boot: Seplos
   bootloader, stage 0, slot A/B, app), every VTOR write (the last one is
   what runs), the backup registers that are not 0 at the end (DR40: what
   the Rust bootloader started),
   the firmware's start lines (OpenSeplos: its build), safe mode, crashes;
   --expect REGEX found after the cut or not; the hash of each --region in
   the flash as the run ended, and whether it equals the reference's; the
   PC tools' results (an update tool on the bus: ok, failed, error).

DIR/sweep.jsonl has one line per run, DIR/ref the reference; the summary
groups the runs by outcome. Selection (--select, several allowed, OR):
  all | erase | program | N | A-B (operation numbers) | addr:LO-HI (the
  operations on these addresses) | stride:K (every K-th) | edges (every
  erase, and the first and last program of each run of consecutive
  programs: where a page or a record starts and ends) | last:K.
"""
import argparse
import concurrent.futures as cf
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FLASH_BASE = 0x08000000


def split_scenario(args):
    """(scenario args without --out / --duration-ms / --node-args, the
    duration, {node: extra args})."""
    rest, extra, dur = [], {}, 30000.0
    it = iter(args)
    for x in it:
        if x == "--out":
            next(it)
        elif x.startswith("--out="):
            pass
        elif x == "--duration-ms":
            dur = float(next(it))
        elif x.startswith("--duration-ms="):
            dur = float(x.split("=", 1)[1])
        elif x == "--node-args":
            k, v = next(it).split("=", 1)
            extra[k] = v
        elif x.startswith("--node-args="):
            k, v = x.split("=", 1)[1].split("=", 1)
            extra[k] = v
        else:
            rest.append(x)
    return rest, dur, extra


def read_oplog(path):
    ops = []
    for line in open(path):
        if line.startswith("#") or not line.strip():
            continue
        n, t, kind, addr, value = line.split()
        ops.append({"n": int(n), "t_ns": int(t), "kind": kind,
                    "addr": int(addr, 16), "value": int(value, 16)})
    return ops


def select(ops, specs):
    if not specs:
        specs = ["all"]
    chosen = set()
    by_n = {o["n"]: o for o in ops}
    for spec in specs:
        if spec == "all":
            chosen |= set(by_n)
        elif spec in ("erase", "program"):
            chosen |= {o["n"] for o in ops if o["kind"] == spec}
        elif spec.startswith("addr:"):
            lo, hi = (int(x, 0) for x in spec[5:].split("-"))
            chosen |= {o["n"] for o in ops if lo <= o["addr"] <= hi}
        elif spec.startswith("stride:"):
            k = int(spec[7:])
            chosen |= {o["n"] for o in ops if o["n"] % k == 0}
        elif spec.startswith("last:"):
            chosen |= {o["n"] for o in ops[-int(spec[5:]):]}
        elif spec == "edges":
            prev = None
            for i, o in enumerate(ops):
                nxt = ops[i + 1] if i + 1 < len(ops) else None
                if o["kind"] == "erase":
                    chosen.add(o["n"])
                else:
                    if not (prev and prev["kind"] == "program" and prev["addr"] + 2 == o["addr"]):
                        chosen.add(o["n"])
                    if not (nxt and nxt["kind"] == "program" and o["addr"] + 2 == nxt["addr"]):
                        chosen.add(o["n"])
                prev = o
        elif "-" in spec:
            a, b = (int(x) for x in spec.split("-"))
            chosen |= {n for n in by_n if a <= n <= b}
        else:
            chosen.add(int(spec))
    return [by_n[n] for n in sorted(chosen) if n in by_n]


START = re.compile(r'OpenSeplos [\d.]+: start (\d+), build b"([^"]*)"')


def verdict(log_text, marker, expect):
    """What the node did after the cut (the log after `marker`)."""
    i = log_text.find(marker) if marker else 0
    after = log_text[i:] if i >= 0 else ""
    v = {"cut_seen": i >= 0 and bool(marker)}
    v["vtor"] = re.findall(r"VTOR <- (0x[0-9A-F]{8})", after)
    v["boot"] = re.findall(r"seplos_emu: boot: (.+?) at [\d.]+ ms", after)
    ends = re.findall(r"seplos_emu: BKP at the end \([\d.]+ ms\): (.*)", after)
    v["bkp"] = {} if not ends or ends[-1].strip() == "all 0" else \
        {k: int(x, 16) for k, x in (kv.split("=") for kv in ends[-1].split())}
    v["builds"] = [b.strip() for _, b in START.findall(after)]
    v["safe_mode"] = bool(re.search(r"[Ss]afe mode", after))
    v["crash"] = bool(re.search(r"panicked|HardFault|crash record|DefaultHandler", after))
    v["resets"] = len(re.findall(r"system reset \(flash", after))
    if expect:
        v["expect"] = bool(re.search(expect, after))
    return v


def region_hashes(flash_path, regions):
    out = {}
    if not os.path.exists(flash_path):
        return out
    data = open(flash_path, "rb").read()
    for name, (lo, hi) in regions.items():
        out[name] = hashlib.sha256(data[lo - FLASH_BASE:hi - FLASH_BASE + 1]).hexdigest()[:12]
    return out


def run_scenario(base, dur, extra, node, out, flash_args, power_back=None):
    os.makedirs(out, exist_ok=True)
    node_args = dict(extra)
    node_args[node] = (node_args.get(node, "") + " " + flash_args).strip()
    cmd = [sys.executable, os.path.join(HERE, "can_scenario.py"), *base,
           "--duration-ms", f"{dur:.0f}", "--out", os.path.join(out, "run")]
    for k, v in node_args.items():
        cmd += ["--node-args", f"{k}={v}"]
    if power_back is not None:
        cmd += ["--power-back", str(power_back)]
    with open(os.path.join(out, "scenario.txt"), "w") as f:
        f.write(shlex.join(cmd) + "\n")
        f.flush()
        r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=HERE)
    return r.returncode


def pc_results(run_dir):
    """The PC tools' results (can_scenario's report), {name: result}."""
    try:
        rep = json.load(open(os.path.join(run_dir, "report.json")))
    except (OSError, ValueError):
        return {}
    return {k: x.get("result") for k, x in (rep.get("pc") or {}).items()}


def outcome_key(v, ref_hashes, hashes, pc=None):
    parts = []
    if v.get("boot"):
        parts.append(" > ".join(v["boot"]))
    if not v["vtor"] and not v["builds"]:
        parts.append("NOTHING STARTED")
    else:
        if v["vtor"]:
            parts.append(f"VTOR {v['vtor'][-1]}")
        if v["builds"]:
            parts.append(f"build {v['builds'][-1]}")
    if v.get("bkp"):
        parts.append("BKP " + " ".join(f"{k}=0x{x:04X}" for k, x in v["bkp"].items()))
    if v["safe_mode"]:
        parts.append("safe mode")
    if v["crash"]:
        parts.append("crash")
    if "expect" in v:
        parts.append("expect ok" if v["expect"] else "EXPECT MISSING")
    for name, h in hashes.items():
        parts.append(f"{name} {'= ref' if h == ref_hashes.get(name) else h}")
    for name, res in (pc or {}).items():     # the class only: ok, failed, error, ...
        parts.append(f"{name} {str(res).split(':')[0]}")
    return ", ".join(parts)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--out", required=True)
    ap.add_argument("--node", default="A", help="the board whose flash is cut")
    ap.add_argument("--select", action="append", default=[])
    ap.add_argument("--kind", choices=["power", "reset"], default="power")
    ap.add_argument("--point", choices=["start", "mid", "end", "rand"], default="rand")
    ap.add_argument("--power-back", type=float, default=500.0, metavar="MS")
    ap.add_argument("--after-ms", type=float, default=8000.0,
                    help="how long a run goes on past its cut (the power back included)")
    ap.add_argument("--flash-init", default=None, metavar="F",
                    help="a whole 256 KB flash file: the start flash of the reference and of every "
                         "cut run (default: the flash as the image loads)")
    ap.add_argument("--flash-args", default="",
                    help="more emulator flash options for every run, e.g. \"--flash-timing typ\"")
    ap.add_argument("--region", action="append", default=[], metavar="NAME=LO-HI",
                    help="a flash region to hash at the end of each run, e.g. slotB=0x08024000-0x0803CFFF")
    ap.add_argument("--expect", default=None, help="a regex the log after the cut must contain")
    ap.add_argument("-j", "--jobs", type=int, default=4)
    ap.add_argument("--max", type=int, default=None, help="at most this many cut runs (evenly spread)")
    ap.add_argument("--reuse-ref", action="store_true", help="keep DIR/ref when it is there")
    ap.add_argument("scenario", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    scen = a.scenario[1:] if a.scenario[:1] == ["--"] else a.scenario
    base, dur, extra = split_scenario(scen)
    regions = {}
    for r in a.region:
        name, rng = r.split("=", 1)
        lo, hi = (int(x, 0) for x in rng.split("-"))
        regions[name] = (lo, hi)
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)

    ref = os.path.join(out, "ref")
    oplog = os.path.join(ref, "flash.oplog")
    if not (a.reuse_ref and os.path.exists(oplog)):
        for f in ("flash.bin", "flash.oplog", "flash.bin.cut"):
            if os.path.exists(os.path.join(ref, f)):
                os.remove(os.path.join(ref, f))
        if a.flash_init:
            os.makedirs(ref, exist_ok=True)
            shutil.copyfile(a.flash_init, os.path.join(ref, "flash.bin"))
        flash = f"--flash-file {ref}/flash.bin --flash-log {oplog} --trace-boot {a.flash_args}"
        code = run_scenario(base, dur, extra, a.node, ref, flash)
        print(f"reference: exit {code}, {ref}", flush=True)
    ops = read_oplog(oplog)
    ref_log = open(os.path.join(ref, "run", f"{a.node}.log"), errors="replace").read()
    ref_v = verdict(ref_log, None, a.expect)
    ref_hashes = region_hashes(os.path.join(ref, "flash.bin"), regions)
    ref_pc = pc_results(os.path.join(ref, "run"))
    print(f"reference: {len(ops)} flash operations "
          f"({sum(o['kind'] == 'erase' for o in ops)} erase), "
          f"outcome {outcome_key(ref_v, ref_hashes, ref_hashes, ref_pc)}"
          + "".join(f"\n  {k}: {r}" for k, r in ref_pc.items()), flush=True)

    chosen = select(ops, a.select)
    if a.max and len(chosen) > a.max:
        step = len(chosen) / a.max
        chosen = [chosen[int(i * step)] for i in range(a.max)]
    print(f"{len(chosen)} cut runs, {a.jobs} at a time", flush=True)

    def one(o):
        d = os.path.join(out, f"cut_{o['n']:06d}")
        for f in ("flash.bin", "flash.bin.cut"):
            if os.path.exists(os.path.join(d, f)):
                os.remove(os.path.join(d, f))
        flash = (f"--flash-file {d}/flash.bin --flash-cut {o['n']}:{a.kind}:{a.point} "
                 f"--flash-cut-seed {o['n']} --trace-boot {a.flash_args}")
        run_dur = min(dur, o["t_ns"] / 1e6 + a.after_ms)
        for attempt in (1, 2):
            for f in ("flash.bin", "flash.bin.cut"):
                if os.path.exists(os.path.join(d, f)):
                    os.remove(os.path.join(d, f))
            if a.flash_init:
                os.makedirs(d, exist_ok=True)
                shutil.copyfile(a.flash_init, os.path.join(d, "flash.bin"))
            code = run_scenario(base, run_dur, extra, a.node, d, flash,
                                power_back=a.power_back if a.kind == "power" else None)
            # Seen once, not reproduced: the powered-on board could not reach
            # the hub (connection refused). Such a run is repeated once.
            if "did not start" not in open(os.path.join(d, "scenario.txt"), errors="replace").read():
                break
            print(f"  cut {o['n']}: the board did not start again (attempt {attempt})", flush=True)
        log = open(os.path.join(d, "run", f"{a.node}.log"), errors="replace").read()
        # After the cut: the line after the firmware's last log lines (which
        # a cut prints after its "FLASH CUT" line).
        v = verdict(log, "power cut: the board is off" if a.kind == "power"
                    else "system reset (flash, RAM", a.expect)
        h = region_hashes(os.path.join(d, "flash.bin"), regions)
        pc = pc_results(os.path.join(d, "run"))
        return {**o, "exit": code, **v, "hashes": h, "pc": pc, "outcome": outcome_key(v, ref_hashes, h, pc)}

    results = []
    with open(os.path.join(out, "sweep.jsonl"), "w") as f, cf.ThreadPoolExecutor(a.jobs) as ex:
        for r in ex.map(one, chosen):
            results.append(r)
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(f"  cut {r['n']} {r['kind']} 0x{r['addr']:08X} @ {r['t_ns'] / 1e6:.1f} ms: "
                  f"{r['outcome']}{'' if r['cut_seen'] else ' (NO CUT SEEN)'}", flush=True)

    groups = {}
    for r in results:
        groups.setdefault(r["outcome"], []).append(r)
    print(f"\n== {len(results)} cuts, {len(groups)} outcomes")
    for k, rs in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        some = ", ".join(f"{r['n']}({r['kind'][0]} 0x{r['addr']:08X})" for r in rs[:6])
        print(f"  {len(rs):5d}  {k}\n         e.g. {some}{' ...' if len(rs) > 6 else ''}")


if __name__ == "__main__":
    main()
