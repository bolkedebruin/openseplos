"""can_hub.py's bus against CAN 2.0 / ISO 11898-1, without emulators.

    python3 -m unittest test_can_hub -v
"""
import json
import os
import tempfile
import unittest

import bank_report
import can_hub as h
import rs485_bus
from can_hub import Frame, Hub, Req


def hub(**kw):
    d = tempfile.mkdtemp()
    p = os.path.join(d, "bus.jsonl")
    return Hub(log_path=p, listen="127.0.0.1:0", quiet=True, **kw), p


def entries(path, frames_only=True):
    with open(path) as f:
        out = [json.loads(x) for x in f]
    return [e for e in out if "res" in e] if frames_only else out


def emu_node(hb, name):
    """An emulator node without a socket: its requests go straight into the
    queue, its outcomes stay in the outbox (hub._take_events)."""
    n = h.EmuNode(name, None, None, {"node": name})
    n.mode_base = "normal"
    n.params.update(bit_ns=hb.bit)
    hb.nodes[name] = n
    return n


def request(n, mb, seq, t, f):
    n.queue[(mb,)] = Req(mb, seq, t, f)


class Bits(unittest.TestCase):
    def test_lengths(self):
        self.assertEqual(len(h.raw_bits(Frame(0x123))), 34)          # SOF..CRC, DLC 0
        self.assertEqual(len(h.raw_bits(Frame(0x123, bytes(8)))), 98)
        self.assertEqual(len(h.raw_bits(Frame(0x123, ext=True))), 54)

    def test_crc_remainder_is_zero(self):
        for f in (Frame(0x351, bytes(range(8))), Frame(0x18FF5001, b"\xAA", ext=True)):
            bits = h.raw_bits(f)
            self.assertEqual(h.crc15(bits), 0)       # message + its CRC divides evenly

    def test_stuffing(self):
        idx, n = h.stuffed_index([0] * 10)
        self.assertEqual(n, 12)                     # a stuff bit after each 5
        self.assertEqual(idx[5], 6)
        idx, n = h.stuffed_index([0, 1] * 5)
        self.assertEqual(n, 10)

    def test_line_format(self):
        self.assertEqual(Frame.from_line("18FF5001#01").ext, True)
        self.assertEqual(Frame.from_line("351#01").ext, False)
        self.assertEqual(Frame(0x5, ext=True).line(), "00000005#")
        self.assertEqual(Frame.from_line("123#R2").dlc, 2)


class Arbitration(unittest.TestCase):
    def test_order_by_id_std_before_ext(self):
        hb, p = hub()
        for name in ("a", "b", "c", "d"):
            hb.add_virtual(name)
        hb.inject(Frame(0x351, b"\1"), "a", t=0)
        hb.inject(Frame(0x305 << 18, b"\2", ext=True), "b", t=0)   # same base as 0x305
        hb.inject(Frame(0x305, b"\3"), "c", t=0)
        hb.inject(Frame(0x18FF5001, b"\4", ext=True), "d", t=0)
        hb.run(5)
        got = [(e["id"], e["ext"], e["res"]) for e in entries(p)]
        # The base id arbitrates first: 0x305 << 18 (base 0x305) beats 0x351.
        self.assertEqual(got, [(0x305, False, "ok"), (0x305 << 18, True, "ok"),
                               (0x351, False, "ok"), (0x18FF5001, True, "ok")])
        first = entries(p)[0]
        self.assertEqual(first["alst"], ["a", "b", "d"])
        # back to back: each starts after the previous end + 3 bits
        e = entries(p)
        for x, y in zip(e, e[1:]):
            self.assertEqual(y["t"], x["end"] + 3 * hb.bit)

    def test_data_beats_remote(self):
        hb, p = hub()
        for name in ("a", "b", "c"):
            hb.add_virtual(name)
        hb.inject(Frame(0x123, rtr=True, dlc=8), "a", t=0)
        hb.inject(Frame(0x123, b"\1" * 8), "b", t=0)
        hb.run(3)
        self.assertEqual([e["rtr"] for e in entries(p)], [False, True])

    def test_join_window_is_one_bit(self):
        hb, p = hub()
        for name in ("a", "b", "c"):
            hb.add_virtual(name)
        hb.inject(Frame(0x400), "a", t=0)
        hb.inject(Frame(0x100), "b", t=hb.bit - 1)       # same bit: arbitrates, wins
        hb.inject(Frame(0x050), "c", t=hb.bit)           # next bit: waits
        hb.run(3)
        self.assertEqual([e["id"] for e in entries(p)], [0x100, 0x050, 0x400])

    def test_frame_duration(self):
        hb, p = hub()
        hb.add_virtual("a")
        hb.add_virtual("b")
        f = Frame(0x351, bytes(8))
        hb.inject(f, "a", t=0)
        hb.run(2)
        e = entries(p)[0]
        _, stuffed = h.stuffed_index(h.raw_bits(f))
        self.assertEqual(e["end"] - e["t"], (stuffed + 10) * hb.bit)


class Acknowledge(unittest.TestCase):
    def test_alone_no_ack_tec_stops_at_128(self):
        hb, p = hub()
        a = emu_node(hb, "a")
        request(a, 0, 1, 0, Frame(0x351, bytes(8)))
        for _ in range(20):
            hb._simulate(hb.t, hb.t + hb.q)
            hb.t += hb.q
        hb._flush_log()
        e = entries(p)
        self.assertTrue(all(x["res"] == "noack" for x in e))
        tecs = [x["tec"]["a"] for x in e]
        self.assertEqual(tecs[:16], list(range(8, 129, 8)))
        self.assertEqual(set(tecs[16:]), {128})                # passive: not counted
        self.assertTrue(a.queue)                               # still pending
        evs = hb._take_events(a, hb.t)
        tx = [x for x in evs if x["k"] == "tx"][0]
        self.assertIn(tx["state"], ("pending", "tx"))       # "tx": on the bus now
        self.assertEqual((tx["ok"], tx.get("terr")), (False, True))
        err = evs[-1]
        self.assertEqual((err["k"], err["tec"], err["lec"]), ("err", 128, h.LEC_ACK))
        self.assertIn("epv", err["rose"])
        # error passive: 8 more bit times between its attempts
        self.assertEqual(e[17]["t"] - e[16]["end"], (3 + 8) * hb.bit)

    def test_second_node_acknowledges(self):
        hb, p = hub()
        a = emu_node(hb, "a")
        emu_node(hb, "b")
        request(a, 0, 1, 0, Frame(0x351, b"\1\2"))
        hb._simulate(0, hb.q)
        hb._flush_log()
        e = entries(p)
        self.assertEqual([(x["res"], x["rx"]) for x in e], [("ok", ["b"])])
        self.assertFalse(a.queue)
        evs = hb._take_events(a, hb.q)
        self.assertEqual(evs[0], {"k": "tx", "mb": 0, "seq": 1, "state": "empty", "ok": True, "t": 0,
                                  "end": e[0]["end"]})
        self.assertEqual(e[0]["req"], {"a": 0})
        rx = hb._take_events(hb.nodes["b"], hb.q)
        self.assertEqual((rx[0]["k"], rx[0]["t"], rx[0]["end"]), ("rx", 0, e[0]["end"]))
        self.assertEqual(rx[0]["data"], "0102")

    def test_event_times_are_bus_time(self):
        # A node that joined (or reset) at 5 ms: the hub sends bus times,
        # the node subtracts its offset (can_hub_client).
        hb, p = hub()
        a, b = emu_node(hb, "a"), emu_node(hb, "b")
        a.offset = b.offset = 5_000_000
        request(a, 0, 1, 6_000_000, Frame(0x351, b"\1"))
        hb._simulate(6_000_000, 7_000_000)
        self.assertEqual(hb._take_events(a, 7_000_000)[0]["t"], 6_000_000)
        self.assertEqual(hb._take_events(b, 7_000_000)[0]["t"], 6_000_000)

    def test_power_on_phase_moves_the_offset(self):
        # can_hub_client BoardClock: a board that powers on 3.5 ms after
        # its start; after a reset (no new power-on) it says phase 0.
        hb, p = hub()
        hb.t = 2_000_000
        n = hb._join(None, None, {"node": "x", "phase": 3_500_000, "skew_ppm": 12.5}, offset=hb.t)
        self.assertEqual(n.offset, 5_500_000)
        hb._flush_log()
        join = [e for e in entries(p, frames_only=False) if e.get("ev") == "join"][0]
        self.assertEqual((join["t"], join["phase"], join["skew_ppm"]), (5_500_000, 3_500_000, 12.5))

    def test_node_in_init_mode_does_not_acknowledge(self):
        hb, p = hub()
        a = emu_node(hb, "a")
        b = emu_node(hb, "b")
        b.mode_base = "init"
        request(a, 0, 1, 0, Frame(0x351))
        hb._simulate(0, hb.q)
        hb._flush_log()
        self.assertEqual(entries(p)[0]["res"], "noack")

    def test_in_flight_at_boundary(self):
        hb, p = hub()
        a = emu_node(hb, "a")
        emu_node(hb, "b")
        request(a, 0, 1, hb.q - 50 * hb.bit, Frame(0x351, bytes(8)))
        hb._simulate(0, hb.q)
        first = hb._take_events(a, hb.q)
        self.assertEqual(first, [{"k": "tx", "mb": 0, "seq": 1, "state": "tx"}])
        hb._simulate(hb.q, 2 * hb.q)
        second = hb._take_events(a, 2 * hb.q)
        self.assertEqual(second[0]["state"], "empty")


class Collisions(unittest.TestCase):
    def test_same_id_two_masters_with_a_listener(self):
        """Two active nodes, same id, different data, a third node: 16 error
        frames (TEC 8..128), then both are passive: the recessive one drops
        out, the other's frame goes through, then the second."""
        hb, p = hub()
        a, b = emu_node(hb, "a"), emu_node(hb, "b")
        emu_node(hb, "gx")
        request(a, 0, 1, 0, Frame(0x355, b"\x10\x00"))
        request(b, 0, 1, 0, Frame(0x355, b"\x20\x00"))       # recessive first: 0x20 > 0x10
        for _ in range(5):
            hb._simulate(hb.t, hb.t + hb.q)
            hb.t += hb.q
        hb._flush_log()
        e = entries(p)
        coll = [x for x in e if x["res"] == "collision"]
        self.assertEqual(len(coll), 16)
        self.assertEqual(coll[0]["tx"], ["a", "b"])
        self.assertEqual(coll[-1]["tec"], {"a": 128, "b": 128})
        self.assertEqual(coll[0]["bit"], 19 + 2)              # first data bit that differs
        ok = [x for x in e if x["res"] == "ok"]
        self.assertEqual([(x["tx"], x["data"]) for x in ok], [(["a"], "1000"), (["b"], "2000")])
        self.assertEqual(ok[0]["dropped"], ["b"])
        evs = hb._take_events(b, hb.t)
        err = [x for x in evs if x["k"] == "err"][-1]
        self.assertEqual(err["lec"], h.LEC_NONE)              # its last frame went out

    def test_same_id_two_nodes_alone_goes_bus_off(self):
        hb, p = hub()
        a, b = emu_node(hb, "a"), emu_node(hb, "b")
        a.params["abom"] = b.params["abom"] = True
        request(a, 0, 1, 0, Frame(0x355, b"\x10"))
        request(b, 0, 1, 0, Frame(0x355, b"\x20"))
        for _ in range(20):
            hb._simulate(hb.t, hb.t + hb.q)
            hb.t += hb.q
        hb._flush_log()
        ev = [x for x in entries(p, frames_only=False) if x.get("ev") == "busoff"]
        self.assertEqual(ev[0]["node"], "b")
        self.assertGreater(ev[0]["tec"], 255)
        # bus-off: b recovers after 128 x 11 recessive bits, at TEC 0
        rec = [x for x in entries(p, frames_only=False) if x.get("ev") == "recover"]
        self.assertTrue(rec and rec[0]["node"] == "b")
        self.assertEqual(rec[0]["t"] - ev[0]["t"], 128 * 11 * hb.bit)

    def test_identical_frames_are_one_frame(self):
        hb, p = hub()
        a, b = emu_node(hb, "a"), emu_node(hb, "b")
        emu_node(hb, "c")
        request(a, 0, 1, 0, Frame(0x35E, b"Seplos"))
        request(b, 2, 7, 0, Frame(0x35E, b"Seplos"))
        hb._simulate(0, hb.q)
        hb._flush_log()
        e = entries(p)
        self.assertEqual([(x["res"], x["tx"], x["rx"]) for x in e], [("ok", ["a", "b"], ["c"])])

    def test_identical_frames_without_a_third_node(self):
        hb, p = hub()
        a, b = emu_node(hb, "a"), emu_node(hb, "b")
        request(a, 0, 1, 0, Frame(0x35E, b"Seplos"))
        request(b, 0, 1, 0, Frame(0x35E, b"Seplos"))
        hb._simulate(0, hb.q)
        hb._flush_log()
        self.assertEqual(entries(p)[0]["res"], "noack")   # transmitters do not ACK


class Partitions(unittest.TestCase):
    def test_split_and_heal(self):
        hb, p = hub()
        for name in ("a", "b", "c"):
            hb.add_virtual(name)
        hb.at(0, "partition a,b c")
        hb.at(0, "inject a:100#01")
        hb.at(2, "inject c:200#02")             # alone in its segment: no ACK
        hb.at(4, "heal")
        hb.run(8)
        e = entries(p)
        self.assertEqual((e[0]["id"], e[0]["rx"]), (0x100, ["b"]))
        c_frames = [x for x in e if x["id"] == 0x200]
        self.assertEqual(c_frames[0]["res"], "noack")
        self.assertEqual(c_frames[-1]["res"], "ok")
        self.assertEqual(sorted(c_frames[-1]["rx"]), ["a", "b"])


class Determinism(unittest.TestCase):
    def test_same_inputs_same_log(self):
        logs = []
        for _ in range(2):
            hb, p = hub()
            for name in ("a", "b", "c"):
                hb.add_virtual(name)
            for k in range(30):
                hb.at(k * 0.3, f"inject {'abc'[k % 3]}:{0x300 + k % 5:03X}#{k:02x}")
            hb.at(4, "partition a b,c")
            hb.at(6, "heal")
            hb.run(12)
            with open(p, "rb") as f:
                logs.append(f.read())
        self.assertEqual(logs[0], logs[1])
        self.assertGreater(len(logs[0]), 1000)


# ------------------------------------------------------------ RS485 ----

def rs_bus(*names, baud=19200, echo=True):
    bus = rs485_bus.Rs485Bus(baud, echo)
    for n in names:
        bus.join(n, 0)
    return bus


def got(out, name):
    """A receiver's events: ("rx", bytes, end of the first byte) / ("idle", t)."""
    return [("rx", bytes(v for _, v in x), x[0][0]) if k == "rx" else ("idle", x)
            for k, x in out.get(name, [])]


class Rs485Wire(unittest.TestCase):
    def test_byte_time_at_the_baud(self):
        self.assertEqual(rs485_bus.Rs485Bus(19200).byte_ns, 520833)
        self.assertEqual(rs485_bus.Rs485Bus(115200).byte_ns, 86806)

    def test_bytes_arrive_at_their_end_then_an_idle_line(self):
        bus = rs_bus("A", "B")
        B = bus.byte_ns
        bus.add_tx("A", 1_000_000, b"\x00\x11\x22")
        # Each byte once it has ended; the idle line a byte after the last.
        out, log = bus.finalize(1_000_000 + B - 1)
        self.assertEqual((out, log), ({}, []))
        out, log = bus.finalize(1_000_000 + 3 * B - 1)
        self.assertEqual(got(out, "B"), [("rx", b"\x00\x11", 1_000_000 + B)])
        self.assertEqual(log, [])
        out, log = bus.finalize(1_000_000 + 4 * B)
        for n in ("A", "B"):                     # the sender hears its echo
            self.assertEqual(got(out, n), [("rx", b"\x22", 1_000_000 + 3 * B),
                                           ("idle", 1_000_000 + 4 * B)])
        self.assertEqual(len(log), 1)
        self.assertEqual((log[0]["t"], log[0]["end"], log[0]["tx"], log[0]["data"], log[0]["garbled"]),
                         (1_000_000, 1_000_000 + 3 * B, ["A"], "001122", False))
        self.assertEqual(bus.finalize(10_000_000), ({}, []))

    def test_bytes_end_by_t_go_out_before_the_burst_ends(self):
        bus = rs_bus("A", "B")
        B = bus.byte_ns
        bus.add_tx("A", 0, bytes(range(1, 11)))
        out, log = bus.finalize(4 * B + 10)          # 4 bytes done, the burst goes on
        self.assertEqual(got(out, "B"), [("rx", bytes([1, 2, 3, 4]), B)])
        self.assertEqual(log, [])
        out, log = bus.finalize(20 * B)
        self.assertEqual(got(out, "B"), [("rx", bytes(range(5, 11)), 5 * B), ("idle", 11 * B)])
        self.assertEqual(log[0]["data"], bytes(range(1, 11)).hex())

    def test_a_boards_bytes_wait_for_its_earlier_ones(self):
        bus = rs_bus("A", "B")
        B = bus.byte_ns
        bus.add_tx("A", 0, b"\x01\x02")
        bus.add_tx("A", B // 2, b"\x03")           # handed over while 0x01 is on the wire
        out, _ = bus.finalize(10 * B)
        self.assertEqual(got(out, "B"), [("rx", b"\x01\x02\x03", B), ("idle", 4 * B)])

    def test_a_collision_garbles_both_for_everyone(self):
        bus = rs_bus("A", "C", "D")
        B = bus.byte_ns
        bus.add_tx("A", 0, b"\x00\xAA\xAA\xAA")
        bus.add_tx("C", 2 * B + B // 3, b"\x00\x55")       # overlaps A's last two bytes
        out, log = bus.finalize(20 * B)
        heard = {n: got(out, n) for n in "ACD"}
        self.assertEqual(heard["A"], heard["C"])
        self.assertEqual(heard["A"], heard["D"])      # the same garbage for every receiver
        rx = heard["D"][0][1]
        self.assertEqual(rx[:2], b"\x00\xAA")         # before the overlap: intact
        self.assertNotEqual(rx, b"\x00\xAA\xAA\xAA")    # A's echo differs: a collision
        # From 2 B to C's end (4.33 B): round(2.33) = 2 garbage bytes.
        self.assertEqual(len(rx), 4)
        self.assertEqual(heard["D"][1], ("idle", 4 * B + B // 3 + B))
        self.assertEqual(len(log), 1)
        self.assertTrue(log[0]["garbled"])
        self.assertEqual(log[0]["tx"], ["A", "C"])
        self.assertEqual(log[0]["datas"], {"A": "00aaaaaa", "C": "0055"})

    def test_no_echo_hears_others_and_garbage_only(self):
        bus = rs_bus("A", "B", echo=False)
        B = bus.byte_ns
        bus.add_tx("A", 0, b"\x01\x02")
        out, _ = bus.finalize(10 * B)
        self.assertNotIn("A", out)                    # its own clean bytes: nothing, no idle
        self.assertEqual(got(out, "B")[0][1], b"\x01\x02")
        bus.add_tx("A", 20 * B, b"\x03")
        bus.add_tx("B", 20 * B + B // 2, b"\x04")
        out, _ = bus.finalize(40 * B)
        self.assertEqual([e[0] for e in got(out, "A")], ["rx", "idle"])   # the garbage
        self.assertEqual(got(out, "A")[0][1], got(out, "B")[0][1])

    def test_idle_needs_a_whole_byte_of_silence(self):
        bus = rs_bus("A", "B", "C")
        B = bus.byte_ns
        bus.add_tx("A", 0, b"\x01")
        bus.add_tx("C", B + B // 2, b"\x02")         # half a byte later: one burst
        bus.add_tx("C", 4 * B, b"\x03")              # 1.5 bytes later: a new burst
        out, log = bus.finalize(10 * B)
        self.assertEqual(got(out, "B"), [("rx", b"\x01\x02", B), ("idle", 3 * B + B // 2),
                                         ("rx", b"\x03", 5 * B), ("idle", 6 * B)])
        self.assertEqual([(e["tx"], e["data"]) for e in log], [(["A", "C"], "0102"), (["C"], "03")])
        self.assertFalse(log[0]["garbled"])

    def test_segments_do_not_hear_each_other(self):
        bus = rs_bus("A", "B", "C", "D")
        B = bus.byte_ns
        bus.partition(0, [["A", "B"], ["C", "D"]])
        bus.add_tx("A", 0, b"\x01")
        bus.add_tx("C", 0, b"\x02")                  # same time, other segment: no collision
        out, log = bus.finalize(10 * B)
        self.assertEqual(got(out, "B")[0][1], b"\x01")
        self.assertEqual(got(out, "D")[0][1], b"\x02")
        self.assertEqual(sorted((e["seg"], e["garbled"]) for e in log), [(0, False), (1, False)])
        bus.cut(20 * B, "B")
        bus.add_tx("A", 30 * B, b"\x03")
        out, _ = bus.finalize(40 * B)
        self.assertNotIn("B", out)                    # cut off: hears nobody
        bus.partition(50 * B, None)
        bus.cut(50 * B, "B", on=False)
        bus.add_tx("C", 60 * B, b"\x04")
        out, _ = bus.finalize(70 * B)
        self.assertEqual(got(out, "B")[0][1], b"\x04")

    def test_noise_and_a_stuck_transceiver_jam_the_line(self):
        bus = rs_bus("A", "B", "C")
        B = bus.byte_ns
        bus.noise(0, 2 * B / 1e6, "A")               # two bytes of noise
        out, log = bus.finalize(10 * B)
        self.assertEqual(len(got(out, "B")[0][1]), 2)
        self.assertEqual((log[0]["jam"], log[0]["tx"], log[0]["garbled"]), (["noise"], [], True))
        bus.stuck(20 * B, 5 * B / 1e6, "C")
        bus.add_tx("A", 21 * B, b"\x00\x11")       # inside the jam
        out, log = bus.finalize(40 * B)
        self.assertEqual(log[0]["tx"], ["A"])
        self.assertEqual(log[0]["jam"], ["stuck:C"])
        self.assertTrue(log[0]["garbled"])
        self.assertNotEqual(got(out, "A")[0][1][1:3], b"\x00\x11")

    def test_a_killed_board_stops_mid_burst(self):
        bus = rs_bus("A", "B")
        B = bus.byte_ns
        bus.add_tx("A", 0, b"\x01\x02\x03\x04")
        bus.leave("A", B + B // 2)                   # during byte 2
        out, log = bus.finalize(10 * B)
        rx = got(out, "B")[0][1]
        self.assertEqual((len(rx), rx[0]), (2, 1))     # byte 2 cut off: garbage
        self.assertTrue(log[0]["garbled"])
        self.assertNotIn("A", out)

    def test_same_inputs_same_garbage(self):
        res = []
        for _ in range(2):
            bus = rs_bus("A", "B", "C")
            B = bus.byte_ns
            bus.add_tx("A", 0, bytes(range(20)))
            bus.add_tx("C", 5 * B + 77, bytes(range(20)))
            bus.noise(40 * B, 1, "A")
            res.append(bus.finalize(10_000 * B))
        self.assertEqual(res[0], res[1])


class Rs485Hub(unittest.TestCase):
    def test_bytes_reach_the_next_run_and_the_log(self):
        hb, p = hub(rs485_baud=115200)
        a, b = emu_node(hb, "A"), emu_node(hb, "B")
        for n in ("A", "B"):
            hb.rs485.join(n, 0)
        hb.t = 1_000_000
        hb._absorb(a, {"ubus": [[200_000, "0011"]]}, 0)      # A sent at 0.2 ms (bus time)
        hb._rs485_step(2_000_000)
        self.assertEqual(b.ubus_rx, [[200_000 + 86806, "0011"]])
        self.assertEqual(b.ubus_idle, [200_000 + 3 * 86806])
        self.assertEqual(a.ubus_rx, b.ubus_rx)               # the echo
        hb._flush_log()
        burst = [e for e in entries(p, frames_only=False) if e.get("bus") == "rs485"]
        self.assertEqual((burst[0]["tx"], burst[0]["data"]), (["A"], "0011"))

    def test_commands(self):
        hb, p = hub(rs485_baud=19200)
        for n in "ABCD":
            emu_node(hb, n)
            hb.rs485.join(n, 0)
        hb.command("rs485_partition A,B C")
        self.assertEqual(hb.rs485.segment("D", 0), 2)        # unnamed: one more segment
        hb.command("rs485_cut B")
        self.assertEqual(hb.rs485.segment("B", 0), ("cut", "B"))
        hb.command("rs485_noise 5 C")
        hb.command("rs485_stuck A 3")
        self.assertEqual([j["attach"] for j in hb.rs485.jams], ["C", "A"])
        hb.command("rs485_heal")
        hb.command("rs485_reconnect B")
        self.assertEqual(hb.rs485.segment("B", 0), 0)
        hb._flush_log()
        evs = [e["ev"] for e in entries(p, frames_only=False) if "ev" in e]
        self.assertEqual(evs, ["rs485_partition", "rs485_cut", "rs485_noise", "rs485_stuck",
                               "rs485_heal", "rs485_reconnect"])
        self.assertEqual(hb.rs485.state_at(0)[1], None)



class Rs485Report(unittest.TestCase):
    # A's claim of address 14 as the emulated firmware sent it (bank::link::rs485).
    CLAIM = bytes.fromhex("000f0e19551019554098e10f1188c86e00")

    def test_a_firmware_burst_decodes(self):
        blocks, bad = bank_report.burst_blocks(self.CLAIM)
        self.assertEqual(bad, 0)
        self.assertEqual(blocks, [(1, 17, 0x1055190E, bytes.fromhex("19554098e10f1188"))])
        bad_crc = bytearray(self.CLAIM)
        bad_crc[14] ^= 1
        self.assertEqual(bank_report.burst_blocks(bytes(bad_crc)), ([], 1))

    def test_frames_of_a_garbled_burst_belong_to_their_sender(self):
        hb = self.CLAIM.hex()
        clean = {"t": 0, "end": 17_000, "seg": 0, "tx": ["A"], "data": hb, "garbled": False}
        frames, st = bank_report.rs485_frames([clean])
        self.assertEqual([(f["tx"], f["id"], f["t"], f["end"]) for f in frames],
                         [(["A"], 0x1055190E, 1000, 17_000)])
        # A collided with C: what got through counts, what did not is lost.
        garbled = dict(clean, tx=["A", "C"], garbled=True, data="00" + "11" * 16,
                       datas={"A": hb, "C": hb.replace("0e1955", "0e1956")})
        frames, st = bank_report.rs485_frames([garbled])
        self.assertEqual((frames, st["collisions"], st["frames_lost"]), ([], 1, 1))


if __name__ == "__main__":
    unittest.main()
