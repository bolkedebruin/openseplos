"""Board definitions (the repository's boards/; seplos_emu.py --board
NAME|FILE).

A board is a JSON file checked against boards/board.schema.json: what the
board brings to the firmware (its current sense, its factory calibration,
its rated and charge current, its default capacity), apart from the
firmware build. The four Seplos BMS 3.0 16S boards are in boards/ (48100 /
48200, V10 / V11; their sources in each file's description and in TODO.md,
"Board variants"). The firmware build reads them too (build.rs).

The check covers the parts of JSON Schema the schema uses (type, required,
properties, additionalProperties, enum, minimum, maximum,
exclusiveMinimum, maxLength, pattern, items), with no dependency; the
schema itself is standard draft 2020-12 for editors and other tools.
"""
import json
import os
import re

BOARDS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "boards")
SCHEMA = os.path.join(BOARDS_DIR, "board.schema.json")

_TYPES = {"object": dict, "array": list, "string": str, "integer": int, "number": (int, float)}


def _check(v, s, path, errs):
    t = s.get("type")
    if t:
        ok = isinstance(v, _TYPES[t]) and not (t in ("integer", "number") and isinstance(v, bool))
        if not ok:
            errs.append(f"{path}: {json.dumps(v)} is not {t}")
            return
    if "enum" in s and v not in s["enum"]:
        errs.append(f"{path}: {json.dumps(v)} not one of {s['enum']}")
    if "minimum" in s and v < s["minimum"]:
        errs.append(f"{path}: {v} < {s['minimum']}")
    if "maximum" in s and v > s["maximum"]:
        errs.append(f"{path}: {v} > {s['maximum']}")
    if "exclusiveMinimum" in s and v <= s["exclusiveMinimum"]:
        errs.append(f"{path}: {v} <= {s['exclusiveMinimum']}")
    if "maxLength" in s and len(v) > s["maxLength"]:
        errs.append(f"{path}: longer than {s['maxLength']}")
    if "pattern" in s and not re.search(s["pattern"], v):
        errs.append(f"{path}: {v!r} does not match {s['pattern']}")
    if t == "object":
        props = s.get("properties", {})
        for k in s.get("required", []):
            if k not in v:
                errs.append(f"{path}: {k} missing")
        for k, x in v.items():
            if k in props:
                _check(x, props[k], f"{path}.{k}", errs)
            elif s.get("additionalProperties") is False:
                errs.append(f"{path}: unknown key {k}")
    if t == "array" and "items" in s:
        for i, x in enumerate(v):
            _check(x, s["items"], f"{path}[{i}]", errs)


def validate(board, schema=None):
    """The schema's complaints about `board` (a dict), [] when it is valid."""
    schema = schema or json.load(open(SCHEMA))
    errs = []
    _check(board, schema, "board", errs)
    # Beyond the schema: the charge current within the rated current
    if not errs and board["max_charge_current_a"] > board["rated_current_a"]:
        errs.append("board.max_charge_current_a: above rated_current_a")
    return errs


def names():
    """The boards in boards/, by name."""
    return sorted(f[:-5] for f in os.listdir(BOARDS_DIR)
                  if f.endswith(".json") and f != "board.schema.json")


def load(name_or_path):
    """A board by name (boards/NAME.json) or from a file, checked."""
    path = name_or_path
    if not os.path.exists(path):
        path = os.path.join(BOARDS_DIR, f"{name_or_path}.json")
    if not os.path.exists(path):
        raise ValueError(f"board {name_or_path!r}: no such file, nor one of {', '.join(names())}")
    b = json.load(open(path))
    errs = validate(b)
    if errs:
        raise ValueError(f"board {path}: " + "; ".join(errs))
    b.setdefault("seplos_builds", [])
    b["calibration"].setdefault("current_offset", 0)
    return b


if __name__ == "__main__":
    # python3 emulator/board.py [FILE..]: check board files (default: boards/)
    import sys
    bad = 0
    for p in sys.argv[1:] or [os.path.join(BOARDS_DIR, f"{n}.json") for n in names()]:
        errs = validate(json.load(open(p)))
        bad += bool(errs)
        print(f"{p}: " + ("; ".join(errs) if errs else "ok"))
    sys.exit(1 if bad else 0)
