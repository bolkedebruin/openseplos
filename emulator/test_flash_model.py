"""The flash controller model (seplos_emu.FlashInterface), without the CPU:
timing and BSY, the program rules, the flash file, the operation log, cuts.

    .venv/bin/python -m unittest test_flash_model -v
"""
import os
import tempfile
import unittest

from seplos_emu import FlashInterface

BASE = 0x08000000
SIZE = 0x40000


class FakeUc:
    """Flash at 0x08000000 and its boot alias at 0, as bytearrays."""

    def __init__(self):
        self.flash = bytearray(b"\xFF" * SIZE)

    def _off(self, addr):
        return addr - BASE if addr >= BASE else addr

    def mem_read(self, addr, n):
        o = self._off(addr)
        return bytes(self.flash[o:o + n])

    def mem_write(self, addr, data):
        o = self._off(addr)
        self.flash[o:o + len(data)] = data


class Clock:
    def __init__(self):
        self.ns = 0

    def __call__(self):
        return self.ns


def store(fi, uc, addr, value, size=2):
    """A CPU store as the emulator does it: the hook, the store, the undo."""
    fi.flash_store(uc, addr, size, value)
    uc.mem_write(addr, value.to_bytes(size, "little"))
    if fi._restore:
        fi.restore_rejected(uc)


def unlock(fi):
    fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)
    fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY2)


def erase(fi, page):
    unlock(fi)
    fi.write(FlashInterface.AR, 4, page)
    fi.write(FlashInterface.CR, 4, FlashInterface.PER)
    fi.write(FlashInterface.CR, 4, FlashInterface.PER | FlashInterface.STRT)


class FlashModel(unittest.TestCase):
    def setUp(self):
        self.uc = FakeUc()
        self.fi = FlashInterface()
        self.fi.uc = self.uc
        self.clock = Clock()
        self.fi.now_ns = self.clock

    def pg(self):
        unlock(self.fi)
        self.fi.write(FlashInterface.CR, 4, FlashInterface.PG)

    def test_default_is_instant(self):
        erase(self.fi, 0x08010000)
        self.assertEqual(self.fi.read(FlashInterface.SR, 4) & 1, 0)
        self.assertTrue(self.fi.read(FlashInterface.SR, 4) & FlashInterface.EOP)

    def test_timing_holds_bsy(self):
        self.fi.timing = "typ"
        erase(self.fi, 0x08010000)
        self.assertEqual(self.fi.read(FlashInterface.SR, 4) & 0x21, 0x01)   # BSY, no EOP
        self.clock.ns = 19_999_999
        self.assertEqual(self.fi.read(FlashInterface.SR, 4) & 1, 1)
        self.clock.ns = 20_000_000
        self.assertEqual(self.fi.read(FlashInterface.SR, 4) & 0x21, 0x20)   # EOP, not busy
        self.pg()
        store(self.fi, self.uc, 0x08010000, 0x1234)
        self.assertEqual(self.fi.read(FlashInterface.SR, 4) & 1, 1)
        self.clock.ns += 52_500
        self.assertEqual(self.fi.read(FlashInterface.SR, 4) & 1, 0)

    def test_program_rules(self):
        self.pg()
        store(self.fi, self.uc, 0x08010000, 0x1234)
        self.assertEqual(self.uc.mem_read(0x08010000, 2), b"\x34\x12")
        store(self.fi, self.uc, 0x08010000, 0x1200)            # not erased: refused
        self.assertEqual(self.uc.mem_read(0x08010000, 2), b"\x34\x12")
        self.assertTrue(self.fi.read(FlashInterface.SR, 4) & FlashInterface.PGERR)
        self.fi.write(FlashInterface.SR, 4, FlashInterface.PGERR)
        store(self.fi, self.uc, 0x08010000, 0x0000)            # 0x0000 over it: allowed
        self.assertEqual(self.uc.mem_read(0x08010000, 2), b"\x00\x00")
        self.fi.zero_ok = False
        store(self.fi, self.uc, 0x08010002, 0x5555)
        store(self.fi, self.uc, 0x08010002, 0x0000)            # the clone rule: refused
        self.assertEqual(self.uc.mem_read(0x08010002, 2), b"\x55\x55")

    def test_oplog_and_file(self):
        with tempfile.TemporaryDirectory() as d:
            self.fi.oplog = open(os.path.join(d, "ops"), "w")
            self.fi.attach_file(os.path.join(d, "flash"), self.uc, None)
            erase(self.fi, 0x08010000)
            self.pg()
            store(self.fi, self.uc, 0x08010000, 0xBEEF, size=4)   # a word: two operations
            self.fi.oplog.close()
            lines = open(os.path.join(d, "ops")).read().split("\n")
            self.assertEqual([l.split()[2:] for l in lines if l][:3],
                             [["erase", "0x08010000", "0xFFFF"],
                              ["program", "0x08010000", "0xBEEF"],
                              ["program", "0x08010002", "0x0000"]])
            self.fi.mirror.flush()
            data = open(os.path.join(d, "flash"), "rb").read()
            self.assertEqual(data[0x10000:0x10004], b"\xEF\xBE\x00\x00")
            # The next power-on: a new flash loaded from the file.
            uc2 = FakeUc()
            FlashInterface().attach_file(os.path.join(d, "flash"), uc2, None)
            self.assertEqual(uc2.mem_read(0x08010000, 4), b"\xEF\xBE\x00\x00")

    def _cut(self, n, kind, point, seed=0):
        cuts = []
        self.fi.cut = (n, kind, point, seed)
        self.fi.on_cut = cuts.append
        return cuts

    def test_partial_erase(self):
        page = 0x08010000
        self.uc.mem_write(page, b"\x00" * 0x800)
        cuts = self._cut(1, "power", "mid")
        erase(self.fi, page)
        self.assertEqual(cuts, ["power"])
        hw = [self.uc.mem_read(page + 2 * k, 2) for k in range(0x400)]
        self.assertEqual(sum(h == b"\xFF\xFF" for h in hw), 0x200)
        self.assertEqual(sum(h == b"\x00\x00" for h in hw), 0x200)

    def test_cut_points_of_an_erase(self):
        page = 0x08010000
        for point, erased in (("start", 0), ("end", 0x400)):
            self.uc.mem_write(page, b"\x00" * 0x800)
            self.fi.ops = 0
            self._cut(1, "power", point)
            erase(self.fi, page)
            n = sum(self.uc.mem_read(page + 2 * k, 2) == b"\xFF\xFF" for k in range(0x400))
            self.assertEqual(n, erased, point)

    def test_partial_program_is_deterministic(self):
        results = []
        for _ in range(2):
            uc = FakeUc()
            fi = FlashInterface()
            fi.uc = uc
            fi.cut = (2, "power", "rand", 7)
            fi.on_cut = lambda kind: None
            unlock(fi)
            fi.write(FlashInterface.CR, 4, FlashInterface.PG)
            store(fi, uc, 0x08010000, 0x1111)
            store(fi, uc, 0x08010002, 0x0000)                # the cut: some bits still 1
            results.append(uc.mem_read(0x08010000, 4))
        self.assertEqual(results[0], results[1])
        self.assertEqual(results[0][:2], b"\x11\x11")
        v = int.from_bytes(results[0][2:], "little")
        self.assertEqual(v & ~0xFFFF, 0)

    def test_partial_program_end_and_start(self):
        for point, want in (("start", b"\xFF\xFF"), ("end", b"\x34\x12")):
            uc = FakeUc()
            fi = FlashInterface()
            fi.uc = uc
            fi.cut = (1, "power", point, 0)
            fi.on_cut = lambda kind: None
            unlock(fi)
            fi.write(FlashInterface.CR, 4, FlashInterface.PG)
            store(fi, uc, 0x08010000, 0x1234)
            self.assertEqual(uc.mem_read(0x08010000, 2), want, point)

    def test_reset_cut_completes_the_operation(self):
        cuts = self._cut(1, "reset", "rand")
        self.pg()
        store(self.fi, self.uc, 0x08010000, 0x1234)
        self.assertEqual(cuts, ["reset"])
        self.assertEqual(self.uc.mem_read(0x08010000, 2), b"\x34\x12")


if __name__ == "__main__":
    unittest.main()


class Lock(unittest.TestCase):
    def setUp(self):
        self.uc = FakeUc()
        self.fi = FlashInterface()
        self.fi.uc = self.uc
        self.faults = []
        self.fi.on_bus_error = lambda: self.faults.append(1)

    def test_locked_at_reset_and_unlocked_by_the_keys(self):
        fi = self.fi
        self.assertEqual(fi.read(FlashInterface.CR, 4) & FlashInterface.LOCK, FlashInterface.LOCK)
        fi.write(FlashInterface.CR, 4, FlashInterface.PG)              # ignored while locked
        self.assertEqual(fi.read(FlashInterface.CR, 4), FlashInterface.LOCK)
        store(fi, self.uc, 0x08010000, 0x1234)                         # no PG: refused
        self.assertEqual(self.uc.mem_read(0x08010000, 2), b"\xFF\xFF")
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY2)
        self.assertEqual(fi.read(FlashInterface.CR, 4) & FlashInterface.LOCK, 0)
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)          # unlocked: no effect
        fi.write(FlashInterface.KEYR, 4, 0x12345678)
        self.assertEqual(self.faults, [])
        fi.write(FlashInterface.CR, 4, FlashInterface.PG)
        fi.write(FlashInterface.SR, 4, FlashInterface.PGERR)
        store(fi, self.uc, 0x08010000, 0x1234)
        self.assertEqual(self.uc.mem_read(0x08010000, 2), b"\x34\x12")
        fi.write(FlashInterface.CR, 4, FlashInterface.LOCK)            # locked again
        fi.write(FlashInterface.CR, 4, FlashInterface.PG)
        self.assertEqual(fi.read(FlashInterface.CR, 4), FlashInterface.LOCK)

    def test_wrong_key_locks_until_reset(self):
        fi = self.fi
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)          # wrong second key
        self.assertEqual(self.faults, [1])
        self.assertTrue(fi.hard_lock)
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY2)
        self.assertEqual(fi.read(FlashInterface.CR, 4) & FlashInterface.LOCK, FlashInterface.LOCK)
        self.assertEqual(len(self.faults), 3)
        self.assertFalse(FlashInterface().hard_lock)                   # a reset: a new model


class UndoHook(unittest.TestCase):
    """A rejected store in the application area is undone before the next
    read of its page (a one-shot read hook)."""

    def test_hook_on_the_page_of_a_rejected_store(self):
        uc = FakeUc()
        hooks = {}
        uc.hook_add = lambda kind, cb, begin, end: hooks.setdefault(len(hooks) + 1, (cb, begin, end)) and len(hooks)
        uc.hook_del = lambda h: hooks.pop(h)
        fi = FlashInterface()
        fi.uc = uc
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY1)
        fi.write(FlashInterface.KEYR, 4, FlashInterface.KEY2)
        fi.write(FlashInterface.CR, 4, FlashInterface.PG)
        fi.flash_store(uc, 0x0803C800, 2, 0x1234)                      # erased: accepted
        uc.mem_write(0x0803C800, b"\x34\x12")
        fi.flash_store(uc, 0x0803C800, 2, 0x4321)                      # rejected
        uc.mem_write(0x0803C800, b"\x21\x43")                          # the store happens
        self.assertEqual(list(hooks.values())[0][1:], (0x0803C800, 0x0803CFFF))
        cb = list(hooks.values())[0][0]
        cb(uc, None, 0x0803C800, 2, 0, None)                           # the next read
        self.assertEqual(uc.mem_read(0x0803C800, 2), b"\x34\x12")
        self.assertEqual(hooks, {})                                    # removed itself
