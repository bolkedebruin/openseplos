#!/usr/bin/env python3
"""Export Victron battery history from Home Assistant into batlog format.

Reads the recorder database read-only and writes the same JSON lines the
logger writes, so `cargo soc-replay` can replay months of history at once.

    python3 ha_export.py /path/to/homeassistant/config/home-assistant_v2.db \\
        data/ha_export.jsonl.gz

Entity ids are those of a Victron (Modbus TCP) integration; adjust
ENTITIES for your setup.
"""
import gzip
import heapq
import json
import sqlite3
import sys

ENTITIES = {
    "sensor.victron_battery_current": "battery/512/Dc/0/Current",
    "sensor.victron_battery_voltage": "battery/512/Dc/0/Voltage",
    "sensor.victron_battery_soc": "battery/512/Soc",
    "sensor.victron_battery_temperature": "battery/512/Dc/0/Temperature",
    "sensor.victron_battery_system_mincellvoltage": "battery/512/System/MinCellVoltage",
    "sensor.victron_battery_system_maxcellvoltage": "battery/512/System/MaxCellVoltage",
    "sensor.victron_battery_info_maxchargecurrent": "battery/512/Info/MaxChargeCurrent",
    "sensor.victron_vebus_battery_current_228": "vebus/275/Dc/0/Current",
}


def main(db, out):
    c = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    ids = {}
    for mid, ent in c.execute("select metadata_id, entity_id from states_meta"):
        if ent in ENTITIES:
            ids[mid] = ENTITIES[ent]

    def rows(mid):
        q = "select state, last_updated_ts from states where metadata_id=? order by last_updated_ts"
        for st, ts in c.execute(q, (mid,)):
            try:
                v = float(st)
            except (TypeError, ValueError):
                continue  # unavailable / unknown
            yield (ts, ids[mid], v)

    n = 0
    with gzip.open(out, "wt") as f:
        for ts, m, v in heapq.merge(*(rows(k) for k in ids)):
            f.write(json.dumps({"t": round(ts, 3), "m": m, "v": v}, separators=(",", ":")) + "\n")
            n += 1
    print(f"{n} samples from {len(ids)} entities -> {out}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
