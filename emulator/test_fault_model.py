"""What ci/fault_scenarios.py relies on in the board model, without the CPU:
the current through the MOSFETs (--fet-current), the config page's failure
switches (flag_dd) and the Victron protocol entry.

    .venv/bin/python -m unittest test_fault_model -v
"""
import types
import unittest

from seplos_emu import (CAN_PROTOCOL_MAP, GPIO, BatteryModel, I2CFuelGauge, SeplosEmulator,
                        build_flash_config)


def board(**outputs):
    """GPIO ports A-E with the named pins (e.g. A10=1) push-pull outputs at
    that level; every other pin an input."""
    b = types.SimpleNamespace(gpio={p: GPIO(f"GPIO{p}") for p in "ABCDE"})
    for name, level in outputs.items():
        port, pin = name[0], int(name[1:])
        r = b.gpio[port].regs
        reg = 0 if pin < 8 else 4
        r[reg] = (r[reg] & ~(0xF << 4 * (pin % 8))) | 0x3 << 4 * (pin % 8)   # output, push-pull
        r[0xC] = (r[0xC] & ~(1 << pin)) | level << pin
    return b


def flows(current, **outputs):
    return SeplosEmulator.fet_current(board(**outputs), current)


class FetCurrent(unittest.TestCase):
    def test_charge_needs_the_charge_fet_or_the_limiter(self):
        self.assertEqual(flows(5000, A11=1), 5000)
        self.assertEqual(flows(5000, E13=1), 5000)
        self.assertEqual(flows(5000, A10=1), 0)        # the discharge FET alone
        self.assertEqual(flows(5000, A11=0, E13=0), 0)
        self.assertEqual(flows(5000), 0)               # pins still inputs

    def test_discharge_needs_the_discharge_or_the_precharge_fet(self):
        self.assertEqual(flows(-5000, A10=1), -5000)
        self.assertEqual(flows(-5000, D0=1), -5000)
        self.assertEqual(flows(-5000, A11=1), 0)
        self.assertEqual(flows(-5000, A10=0), 0)

    def test_no_current_flows_as_it_is(self):
        self.assertEqual(flows(0), 0)

    def test_the_fuel_gauge_reads_the_gated_current(self):
        bat = BatteryModel()
        bat.pack_current = -12000
        fg = I2CFuelGauge(bat, gate=lambda i: 0)
        fg.i2c_write(1)
        fg.i2c_start(True)
        self.assertEqual([fg.i2c_read(), fg.i2c_read()], [0, 0])
        fg.gate = None
        fg.i2c_start(True)
        self.assertEqual(fg.i2c_read() << 8 | fg.i2c_read(), -12000 & 0xFFFF)


class ConfigPage(unittest.TestCase):
    def test_failure_switches(self):
        self.assertEqual(build_flash_config({})[0xDD], 0x00)
        self.assertEqual(build_flash_config({"flag_dd": 0x6F})[0xDD], 0x6F)

    def test_victron_is_entry_5(self):
        self.assertEqual(CAN_PROTOCOL_MAP["victron"], 5)
        self.assertEqual(build_flash_config({"can_protocol": "victron"})[0xD0], 5)


if __name__ == "__main__":
    unittest.main()
