"""pc_nodes on the hub's RS485 bus (wire model), and the pack chain's glue,
without emulators.

    python3 -m unittest test_pc_nodes -v
"""
import json
import os
import tempfile
import unittest

import can_hub as h
import pc_nodes
from pc_nodes import PcNode, crc16


def responder(addr=0, delay_s=0.005):
    """A Modbus slave as a PC-tool function (the board's part in a test):
    answers FC04/FC01 reads to `addr` after delay_s."""
    def run(link):
        buf = b""
        while True:
            d = link.recv(1.0)
            if d:
                buf += d
            while len(buf) >= 8:
                q = buf[:8]
                if q[0] != addr or crc16(q[:6]) != q[6:]:
                    buf = buf[1:]
                    continue
                buf = buf[8:]
                fc, n = q[1], q[4] << 8 | q[5]
                body = bytes([addr, fc, 2 * n]) + bytes(2 * n) if fc == 4 else \
                    bytes([addr, fc, (n + 7) // 8]) + bytes((n + 7) // 8)
                link.sleep(delay_s)
                link.sendall(body + crc16(body))
    return run


def hub(**kw):
    d = tempfile.mkdtemp()
    p = os.path.join(d, "bus.jsonl")
    return h.Hub(log_path=p, listen="127.0.0.1:0", quiet=True, quantum_us=500, **kw), p


def batlog_vs(*slaves, ms=4500, batlog_baud=19200):
    hb, p = hub(rs485_baud=19200, rs485_model="wire")
    for name, addr, baud in slaves:
        hb.add_pc(PcNode(name, responder(addr), baud=baud, usb_latency_ms=0))
    bl = hb.add_pc(pc_nodes.make(f"batlog:usb_ms=0,baud={batlog_baud}"))
    hb.run(ms)
    return bl.report(), hb


class PcTools(unittest.TestCase):
    def test_batlog_against_one_slave(self):
        r, hb = batlog_vs(("bms", 0, 19200))
        self.assertEqual(r["by_status"], {"ok": r["requests"]})
        self.assertGreaterEqual(r["requests"], 12)             # 3 per second, plus the slow reads
        # FC04 0x1000 n=18: 8 + 41 bytes at 19200 and 5 ms: about 30 ms.
        first = r["lat_ms"]["p50"]
        self.assertTrue(25 < first < 80, first)

    def test_a_slave_at_another_baud_never_answers_right(self):
        r, _ = batlog_vs(("bms", 0, 115200))
        self.assertEqual(r["by_status"].get("ok", 0), 0)

    def test_two_slaves_at_one_address_collide(self):
        r, hb = batlog_vs(("bms1", 0, 19200), ("bms2", 0, 19200))
        # In phase they answer the same bytes at the same time (a wired AND
        # of equal bits); out of phase they garble. Here both answer at once:
        self.assertEqual(r["by_status"].get("ok", 0), r["requests"])
        # A slower second slave: its answer runs into the first.
        hb2, p = hub(rs485_baud=19200, rs485_model="wire")
        hb2.add_pc(PcNode("bms1", responder(0, 0.005), baud=19200, usb_latency_ms=0))
        hb2.add_pc(PcNode("bms2", responder(0, 0.006), baud=19200, usb_latency_ms=0))
        bl = hb2.add_pc(pc_nodes.make("batlog:usb_ms=0"))
        hb2.run(2500)
        self.assertEqual(bl.report()["by_status"].get("ok", 0), 0)
        self.assertGreater(hb2.rs485.stats["garbled"], 0)

    def test_studio_burst(self):
        hb, p = hub(rs485_baud=19200, rs485_model="wire")
        hb.add_pc(PcNode("bms", responder(0), baud=19200, usb_latency_ms=0))
        st = hb.add_pc(pc_nodes.make("studio:addrs=0"))
        hb.run(6000)
        r = st.report()
        self.assertEqual(r["result"], "ok")
        self.assertEqual(r["requests"], len(pc_nodes.STUDIO_READS))
        self.assertEqual(r["success"], 1.0)

    def test_blupdate_tool(self):
        """bl-channel's blupdate.session as a PC tool: loaded from
        BLUPDATE_TOOLS, ADDR set, run after the delay; Failed is a result."""
        d = tempfile.mkdtemp()
        with open(os.path.join(d, "blupdate.py"), "w") as f:
            f.write(
                "ADDR = None\nNAMES = {0: 'A', 1: 'B'}\n"
                "class Failed(Exception):\n    pass\n"
                "def session(link, images, chunk=240, say=None, wait_s=60.0):\n"
                "    say(f'addr {ADDR} images {[len(i) for i in images]} chunk {chunk} at {link.time():.2f}')\n"
                "    q = bytes([ADDR, 4, 0xB0, 0, 0, 1])\n"
                "    link.sendall(q)\n"
                "    if images[0] == b'bad':\n"
                "        raise Failed('preconditions failing')\n"
                "    return 1\n")
        img = os.path.join(d, "a.bin")
        open(img, "wb").write(b"\x01" * 300)
        bad = os.path.join(d, "bad.bin")
        open(bad, "wb").write(b"bad")
        old = os.environ.get("BLUPDATE_TOOLS")
        os.environ["BLUPDATE_TOOLS"] = d
        try:
            hb, p = hub(rs485_baud=115200, rs485_model="wire")
            ok = hb.add_pc(pc_nodes.make(f"blupdate:images={img}+{img},addr=3,chunk=120,delay=1.5,"
                                         "baud=115200,usb_ms=0,name=good"))
            no = hb.add_pc(pc_nodes.make(f"blupdate:images={bad},baud=115200,usb_ms=0,name=bad"))
            hb.run(2500)
        finally:
            if old is None:
                os.environ.pop("BLUPDATE_TOOLS")
            else:
                os.environ["BLUPDATE_TOOLS"] = old
        r = ok.report()
        self.assertEqual(r["result"], "ok")
        self.assertEqual(r["log"][0], [1500.0, "addr 3 images [300, 300] chunk 120 at 1.50"])
        self.assertEqual(r["log"][-1][1], "slot B written and verified")
        self.assertEqual(no.report()["result"], "failed: preconditions failing")

    def test_deterministic_log(self):
        def go():
            hb, p = hub(rs485_baud=19200, rs485_model="wire")
            hb.add_pc(PcNode("bms", responder(0), baud=19200, usb_latency_ms=0))
            hb.add_pc(pc_nodes.make("batlog"))
            hb.run(2500)
            return open(p).read()
        self.assertEqual(go(), go())


class Quantum(unittest.TestCase):
    def test_a_node_faster_than_the_quantum_is_logged(self):
        hb, p = hub(rs485_baud=19200, rs485_model="wire")          # 500 us: 19200's byte time
        hb.add_pc(pc_nodes.make("batlog"))
        hb.add_pc(pc_nodes.make("batlog:name=fast,baud=115200"))   # 80 us needed
        hb._flush_log()
        evs = [json.loads(x) for x in open(p) if "rs485_quantum" in x]
        self.assertEqual([(e["node"], e["need_us"], e["quantum_us"]) for e in evs], [("fast", 80, 500)])

    def test_derived(self):
        import rs485_bus
        self.assertEqual(rs485_bus.quantum_us([19200] + list(pc_nodes.spec_bauds("updater:app_baud=115200"))), 80)
        self.assertEqual(rs485_bus.quantum_us([19200] + list(pc_nodes.spec_bauds("batlog"))), 500)


def emu_node(hb, name, hello):
    n = h.EmuNode(name, None, None, hello)
    n.sent = []
    n.send = n.sent.append
    hb.nodes[name] = n
    return n


class ChainGlue(unittest.TestCase):
    def test_pins_reach_the_neighbour_a_quantum_later(self):
        hb, p = hub()
        hb.set_chain(["A", "B"])
        a = hb._join(None, None, {"node": "A", "chain": True}, offset=0)
        b = hb._join(None, None, {"node": "B", "chain": True}, offset=0)
        for n in (a, b):
            n.send = lambda m, n=n: setattr(n, "last", m)
            n.close = lambda: None
        hb._send_run(b, 0, 500_000)
        self.assertEqual(sorted(x[1:] for x in b.last["pins_in"]),
                         [[3, "float"], [6, "gnd"]])            # a pack above
        hb._absorb(a, {"pins": [[100_000, 4, "od0"]]}, 0)
        hb._send_run(b, 500_000, 1_000_000)
        self.assertEqual(b.last["pins_in"], [[600_000, 3, "od0"]])
        hb.command("chain_break A B")
        hb._send_run(b, 1_000_000, 1_500_000)
        self.assertEqual(sorted(x[1:] for x in b.last["pins_in"]), [[3, None], [6, None]])
        self.assertEqual([e["ev"] for e in hb.chain.log], ["chain", "chain_break"])
        self.assertEqual(hb.chain.log[0], {"t": 100_000, "ev": "chain", "node": "A", "pin": 4,
                                           "drive": "od0"})


if __name__ == "__main__":
    unittest.main()
