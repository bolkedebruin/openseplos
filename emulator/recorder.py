"""
BMS Behavior Recorder — captures firmware state over time for analysis.

Records timestamped snapshots of all BMS state during emulation.
Useful for comparing behavior across firmware versions and scenarios.

Output formats: CSV (for plotting) and JSON (for programmatic analysis).
vtime_ms is the emulator's guest clock (SeplosEmulator.guest_ms, see
scenarios.py), not wall time (wall_s).
"""

import csv
import json
import time
import os
import logging

log = logging.getLogger("recorder")


class Recorder:
    """Records BMS state snapshots at regular intervals."""

    def __init__(self, output_dir="recordings", prefix="bms"):
        self.output_dir = output_dir
        self.prefix = prefix
        self.records = []
        self.metadata = {}
        self._started = False

    def start(self, firmware_name="", scenario_name="", protocol=""):
        """Start a new recording session."""
        os.makedirs(self.output_dir, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.basename = f"{self.prefix}_{ts}"
        self.metadata = {
            "firmware": firmware_name,
            "scenario": scenario_name,
            "protocol": protocol,
            "start_wall": time.time(),
            "start_time": ts,
        }
        self.records = []
        self._started = True
        log.info(f"Recording started: {self.basename}")

    def snapshot(self, vtime_ms, battery, display, can_frames=None):
        """Capture a state snapshot."""
        if not self._started:
            return

        record = {
            "vtime_ms": vtime_ms,
            "wall_s": round(time.time() - self.metadata["start_wall"], 2),
            # Battery model (input)
            "pack_v": round(battery.pack_voltage / 100, 2),
            "pack_i": round(battery.pack_current / 100, 2),
            "soc_permille": battery.soc_permille,
            "cell_voltages": list(battery.cell_voltages),
            "cell_temps_01c": list(battery.cell_temps),
            # Display (firmware output via Modbus/RAM)
            "disp_pack_v": round(display.pack_v, 2),
            "disp_pack_i": round(display.pack_i, 2),
            "disp_soc": round(display.soc, 1),
            "disp_cells": list(display.cells) if display.cells else [],
            "disp_temps": list(display.temps) if display.temps else [],
            "disp_faults": list(display.faults) if isinstance(display.faults, tuple) else [0, 0],
            "disp_mosfet": display.mosfet,
            "disp_flags": display.flags,
            # Scenario
            "scenario_label": getattr(display, 'scenario_label', ''),
        }

        if can_frames:
            record["can_frames"] = [
                {"id": f"0x{cid:03X}", "data": data.hex()}
                for cid, data in can_frames[-5:]
            ]

        self.records.append(record)

    def stop(self):
        """Stop recording and write files."""
        if not self._started:
            return
        self._started = False
        self.metadata["end_wall"] = time.time()
        self.metadata["duration_s"] = round(
            self.metadata["end_wall"] - self.metadata["start_wall"], 1)
        self.metadata["snapshots"] = len(self.records)

        if not self.records:
            log.warning("No snapshots recorded")
            return

        # Write CSV
        csv_path = os.path.join(self.output_dir, self.basename + ".csv")
        self._write_csv(csv_path)

        # Write JSON
        json_path = os.path.join(self.output_dir, self.basename + ".json")
        self._write_json(json_path)

        log.info(f"Recording saved: {csv_path} ({len(self.records)} snapshots)")

    def _write_csv(self, path):
        """Write flat CSV for easy plotting."""
        if not self.records:
            return

        # Determine max cell count
        max_cells = max(len(r["cell_voltages"]) for r in self.records)

        fieldnames = [
            "vtime_ms", "wall_s",
            "pack_v", "pack_i", "soc_permille",
            "disp_pack_v", "disp_pack_i", "disp_soc",
            "disp_mosfet", "disp_faults_1", "disp_faults_2", "disp_flags",
            "scenario_label",
        ]
        # Add per-cell columns
        for i in range(max_cells):
            fieldnames.append(f"cell_{i+1}_mv")
        for i in range(max_cells):
            fieldnames.append(f"disp_cell_{i+1}_mv")

        with open(path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction='ignore')
            writer.writeheader()
            for r in self.records:
                row = dict(r)
                row["disp_faults_1"] = r["disp_faults"][0]
                row["disp_faults_2"] = r["disp_faults"][1]
                for i, mv in enumerate(r["cell_voltages"]):
                    row[f"cell_{i+1}_mv"] = mv
                for i, mv in enumerate(r.get("disp_cells", [])):
                    row[f"disp_cell_{i+1}_mv"] = mv
                writer.writerow(row)

    def _write_json(self, path):
        """Write JSON with full detail including metadata."""
        with open(path, 'w') as f:
            json.dump({
                "metadata": self.metadata,
                "records": self.records,
            }, f, indent=2)
