"""pc_report on a synthetic bus log, without emulators.

    python3 -m unittest test_pc_report -v
"""
import json
import os
import tempfile
import unittest

import pc_report

MS = 1_000_000


def burst(t, end, tx, data, garbled=False, datas=None):
    e = {"bus": "rs485", "t": t * MS, "end": end * MS, "seg": 0, "tx": tx, "data": data, "garbled": garbled}
    if datas:
        e["datas"] = datas
    return e


class PcReport(unittest.TestCase):
    def test_collisions_line_and_update(self):
        log = [
            burst(100, 110, ["A"], "00" + "11" * 15),                       # a bank burst
            burst(200, 205, ["batlog"], "0104100000127516"),                 # a PC request
            burst(206, 230, ["A"], "010424" + "00" * 38),                   # A's Modbus answer
            burst(300, 320, ["B", "batlog"], "ffff", True,
                  {"B": "00" + "22" * 15, "batlog": "0204100000127516"}),   # bank x PC
            {"t": 1000 * MS, "ev": "reset", "node": "C"},
            burst(1500, 1510, ["A"], "00" + "33" * 15),                     # bank during the update
            burst(4000, 4010, ["C"], "f8" + "44" * 15),                     # C back (reserved first byte)
        ]
        d = tempfile.mkdtemp()
        p = os.path.join(d, "bus.jsonl")
        with open(p, "w") as f:
            for e in log:
                f.write(json.dumps(e) + "\n")
        pc = {"batlog": {"requests": 3, "success": 0.67, "by_status": {"ok": 2, "bad": 1},
                         "lat_ms": {"p50": 30}, "all": [[200.0, "r", "ok", 30.0], [300.0, "r", "bad", None],
                                                        [2300.0, "r", "ok", 250.0]]},
              "updater": {"result": "ok", "phases": [[0.95, "bank quiet (0x1518 = 0 to address 0)"],
                                                     [3.9, "WFG -> B"]]}}
        r = pc_report.analyse(p, pc)
        self.assertEqual(r["collisions"]["bank_vs_pc"], 1)
        self.assertEqual(r["collisions"]["bank_vs_pc_first"][0], {"ms": 300.0, "pc": ["batlog"], "bank": ["B"]})
        t = r["tools"]["batlog"]
        self.assertEqual(t["late"], 1)
        self.assertEqual(t["failures"], [{"ms": 300.0, "req": "r", "status": "bad", "gap_ms": 100.0}])
        u = r["update"]
        self.assertEqual((u["target"], u["bank_bursts_during"], u["bank_senders_during"]), ("C", 1, ["A"]))
        self.assertEqual(u["target_back_ms"], 100.0)                    # 4.0 s - WFG 3.9 s
        self.assertGreater(r["line_pct"]["bank"], 0)
        self.assertGreater(r["line_pct"]["pc"], 0)


if __name__ == "__main__":
    unittest.main()
