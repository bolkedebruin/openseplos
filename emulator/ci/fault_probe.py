#!/usr/bin/env python3
"""seplos_emu with a test probe: what the board shows from outside, as a
JSON-lines event log in guest time, and faults injected on a schedule.
ci/fault_scenarios.py runs it; it can be run by hand too:

    uv run --project emulator --no-sync emulator/ci/fault_probe.py \\
        --events ev.jsonl [--faults '[...]'] [--keepalive FROM:TO] \\
        <firmware> [seplos_emu options: --scenario, --stop-ms, ...]
    ... fault_probe.py --print-config CONFIG    the config page for CONFIG, hex

Events (one JSON object per line, "t" = guest ms since power-on):

  {"k": "pin", "pin": "PA10", "v": 0|1}    a MOSFET gate or output pin
        changed (its output level; 0 while the pin is not an output), at
        the guest time of the firmware's GPIO write (not at the end of the
        batch, which can be milliseconds later while the firmware sleeps):
        PA10 discharge, PA11 charge, PD0 precharge, PB11 precharging,
        PE12 heater, PE13 current limiter, PE9 power hold, PD11 alarm,
        PC4 fault (CLAUDE.md, "Hardware")
  {"k": "can", "id": 0x351, "d": "hex"}    a CAN2 frame the firmware sent
  {"k": "mb", "fc": 1|4, "reg": R, "d": "hex"|null}   a Modbus answer on
        UART4 (the PC port, address 0): FC01 0x1200 x 144 (the status
        bits, runtime+0x58..0x69) and FC04 0x1000 x 18 (the pack block),
        each every --modbus-period ms of guest time; null = no answer
  {"k": "step", "i": N, "label": "..."}    the battery scenario's step N
        started (scenarios.py; the battery model holds its values)
  {"k": "fault", "name": "...", "on": true|false}   an injected fault
        started / ended
  {"k": "afe_bal", "reg": 0x41|0x42, "v": V}   the firmware wrote the
        AFE's balance register (BALANCEH 0x41: cells 9-16, BALANCEL 0x42:
        cells 1-8; src/measure/afe.rs)

Faults (--faults, a JSON list of {"name", "from", "to"}; ms since
power-on, "to" may be omitted = to the end):

  afe_nack      the AFE (I2C 0x1A) does not acknowledge its address
  afe_crc       the AFE answers every read with a wrong CRC byte
  fg_nack       the fuel gauge (I2C 0x40) does not acknowledge
  fg_offset:N   the fuel gauge's current reads N (10 mA units, signed) off
                the current that flows: an offset the zero calibration
                did not take out
  afe_stuck:K   the AFE's reading of cell K (0-15) stays at its value when
                the fault started (a frozen channel)
  ntc_open:N    ADC position N (0-3 cell NTCs 1-4, 4 ambient, 5 power
                NTC as the firmware's scan reads them) at 4095 counts
  ntc_short:N   the same at 0 counts
  short         the output shorted: the short-circuit comparator (PA9,
                with its EXTI9 edge) high while the discharge FET (PA10)
                is on, and the voltage across the discharge FET (PB1, ADC
                position 6) the whole pack voltage, so a precharge sees
                no output voltage (src/outputs/mosfet_drive.rs)

--keepalive FROM:TO sends the inverter's keepalive (CAN 0x305) into
CAN2's receive path every second from FROM to TO ms ({"k": "keepalive"}
for each).
"""
import json
import os
import struct
import sys

EMU_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, EMU_DIR)

UART4 = 0x40004C00
# The pins the probe reports (CLAUDE.md, "Hardware"; src/outputs/mosfet_drive.rs).
PINS = [("A", 10), ("A", 11), ("D", 0), ("B", 11), ("E", 12), ("E", 13),
        ("E", 9), ("D", 11), ("C", 4)]
MB_REQUESTS = [(1, 0x1200, 144), (4, 0x1000, 18)]
MB_TIMEOUT_MS = 300

STATE = {"emu": None, "out": None}


def now_ms():
    emu = STATE["emu"]
    return round(emu.since_power_on_ms(), 3) if emu else 0.0


def emit(kind, **kw):
    out = STATE["out"]
    if out is None:
        return
    kw = {"t": now_ms(), "k": kind, **kw}
    out.write(json.dumps(kw, separators=(",", ":")) + "\n")


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def mb_request(fc, reg, n, addr=0):
    f = bytes([addr, fc, reg >> 8, reg & 0xFF, n >> 8, n & 0xFF])
    return f + struct.pack("<H", crc16(f))


def pin_level(emu, port, pin):
    """The pin's output level: ODR when it is configured as an output."""
    r = emu.gpio[port].regs
    cr = r.get(0, 0) | (r.get(4, 0) << 32)
    if (cr >> (4 * pin)) & 3 == 0:      # input mode
        return 0
    return (r.get(0xC, 0) >> pin) & 1


class Faults:
    """The fault schedule, applied through patched device models."""

    def __init__(self, plan):
        self.plan = plan
        self.active = set()

    def on(self, name):
        return name in self.active

    def update(self):
        t = now_ms()
        for f in self.plan:
            want = f["from"] <= t < f.get("to", float("inf"))
            if want and f["name"] not in self.active:
                self.active.add(f["name"])
                emit("fault", name=f["name"], on=True)
            elif not want and f["name"] in self.active:
                self.active.discard(f["name"])
                emit("fault", name=f["name"], on=False)
        emu = STATE["emu"]
        self._pa9(emu, "short" in self.active and pin_level(emu, "A", 10))

    @staticmethod
    def _pa9(emu, high):
        """PA9 (IDR bit 9) and its edge on EXTI line 9 (the EXTI model sets
        PR when the firmware armed that edge, and the EXTI9_5 interrupt)."""
        regs = emu.gpio["A"].regs
        was = bool(regs.get(0x08, 0) & 0x200)
        if bool(high) != was:
            regs[0x08] = (regs.get(0x08, 0) | 0x200) if high else (regs.get(0x08, 0) & ~0x200)
            emu.exti.edge(9, bool(high))


FAULTS = Faults([])


def install_fault_hooks(seplos_emu):
    afe_start = seplos_emu.I2CAFE.i2c_start
    afe_resp = seplos_emu.I2CAFE._build_read_response
    afe_write = seplos_emu.I2CAFE.i2c_write
    fg_start = seplos_emu.I2CFuelGauge.i2c_start
    fg_resp = seplos_emu.I2CFuelGauge._build_response
    frozen = {}
    adc_values = seplos_emu.BatteryModel.get_adc_values

    def afe_i2c_start(self, is_read):
        if FAULTS.on("afe_nack"):
            return False                # no ACK: as if the chip were absent
        self._probe_w = None if is_read else []
        return afe_start(self, is_read)

    def afe_i2c_write(self, byte):
        # The balance registers: [reg, data, crc] after the address
        w = getattr(self, "_probe_w", None)
        if w is not None:
            w.append(byte)
            if len(w) == 3 and w[0] in (0x41, 0x42):
                emit("afe_bal", reg=w[0], v=w[1])
        return afe_write(self, byte)

    def afe_build(self):
        stuck = [int(n.partition(":")[2]) for n in FAULTS.active if n.startswith("afe_stuck:")]
        for k in list(frozen):
            if k not in stuck:
                del frozen[k]
        saved = None
        if stuck and self.reg_addr == 0x4E:
            # the frozen cells' values in place of the battery's for this read
            saved = self.battery.cell_voltages
            cells = [saved[i % len(saved)] for i in range(16)]
            for k in stuck:
                cells[k] = frozen.setdefault(k, cells[k])
            self.battery.cell_voltages = cells
        try:
            afe_resp(self)
        finally:
            if saved is not None:
                self.battery.cell_voltages = saved
        if FAULTS.on("afe_crc") and self.read_buf:
            self.read_buf[-1] ^= 0xFF   # the CRC byte

    def fg_i2c_start(self, is_read):
        if FAULTS.on("fg_nack"):
            return False
        return fg_start(self, is_read)

    def fg_build(self):
        fg_resp(self)
        off = sum(int(n.partition(":")[2]) for n in FAULTS.active if n.startswith("fg_offset:"))
        if off and self.reg_addr == 1 and len(self.read_buf) == 2:
            raw = int.from_bytes(bytes(self.read_buf), "big", signed=True) + off
            v = max(-32000, min(32000, raw)) & 0xFFFF
            self.read_buf = [v >> 8, v & 0xFF]

    def get_adc_values(self):
        v = list(adc_values(self))
        if FAULTS.on("short"):
            # PB1 reads the voltage across the discharge FET: x 0x108EA >> 12
            # = mV (mosfet_drive::across_fet_mv); here just below the cell
            # sum, an output at 0 V
            v[6] = min(4095, sum(self.cell_voltages) * 4096 // 0x108EA)
        for name in FAULTS.active:
            kind, _, pos = name.partition(":")
            if kind in ("ntc_open", "ntc_short"):
                v[int(pos)] = 4095 if kind == "ntc_open" else 0
        return v

    seplos_emu.I2CAFE.i2c_start = afe_i2c_start
    seplos_emu.I2CAFE._build_read_response = afe_build
    seplos_emu.I2CAFE.i2c_write = afe_i2c_write
    seplos_emu.I2CFuelGauge.i2c_start = fg_i2c_start
    seplos_emu.I2CFuelGauge._build_response = fg_build
    seplos_emu.BatteryModel.get_adc_values = get_adc_values


def install_pin_hook(seplos_emu):
    """The reported pins' changes at the time of the GPIO write: the probe
    is polled only between batches of 10 000 instructions, and a batch in
    which the firmware sleeps (WFI, the engine's clock skipping ahead) can
    span several ms of guest time, so a pin seen at the batch's end can
    have changed milliseconds earlier (an output-short handler's PA10 write
    6 us after the PA9 edge was stamped 3 ms late). Only writes that can
    change a reported pin rescan: CRL/CRH and ODR, and BSRR/BRR with one of
    those pins' bits (not the bit-banged I2C on the same ports)."""
    G = seplos_emu.GPIO
    masks = {}
    for port, pin in PINS:
        masks[f"GPIO{port}"] = masks.get(f"GPIO{port}", 0) | (1 << pin)
    orig = G.write

    def write(self, offset, size, value):
        orig(self, offset, size, value)
        probe = STATE.get("probe")
        m = masks.get(self.name)
        if probe is None or m is None:
            return
        off = offset & ~3
        if off == G.BSRR:
            hit = value & m or (value >> 16) & m
        elif off == G.BRR:
            hit = value & m
        else:
            hit = off in (G.CRL, G.CRH, G.ODR)
        if hit:
            probe.scan_pins()

    G.write = write


class Probe:
    """In place of the PC port link (seplos_emu.ModbusDisplayLink): polled
    after every batch of guest instructions."""

    def __init__(self, usart, display, uc, mb_period, keepalive, **_):
        STATE["probe"] = self
        self.uc = uc
        self.mb_period = mb_period
        self.keepalive = keepalive
        self.pins = {}
        self.step = None
        self.mb_next = 0.0
        self.mb_i = 0
        self.mb_wait = None             # (fc, reg, n, sent at)
        self.mb_rx = bytearray()
        self.ka_next = keepalive[0] if keepalive else None
        uc.ctl_uart_tx_pop(UART4)       # nothing from before

    def poll(self):
        emu = STATE["emu"]
        t = now_ms()
        FAULTS.update()
        self.scan_pins()
        sc = emu.scenario_runner.active
        step = (sc.current_step, sc.steps[sc.current_step].label) if sc and sc.started else None
        if step and step != self.step:
            self.step = step
            emit("step", i=step[0], label=step[1])
        if self.ka_next is not None and t >= self.ka_next:
            if t < self.keepalive[1]:
                import bxcan
                emu.can2.receive(bxcan.Frame(0x305, bytes(8)))
                emit("keepalive")
                self.ka_next += 1000
            else:
                self.ka_next = None
        self._modbus(t)
        STATE["out"].flush()

    def scan_pins(self):
        """A "pin" event for each reported pin whose level changed. Called
        from the GPIO model's write (`install_pin_hook`), so the event has
        the write's guest time, and after every batch."""
        emu = STATE["emu"]
        for port, pin in PINS:
            v = pin_level(emu, port, pin)
            name = f"P{port}{pin}"
            if self.pins.get(name) != v:
                self.pins[name] = v
                emit("pin", pin=name, v=v)

    def _modbus(self, t):
        data = self.uc.ctl_uart_tx_pop(UART4)
        if data:
            self.mb_rx += bytes(data)
        if self.mb_wait:
            fc, reg, n, sent = self.mb_wait
            want = 5 + (n + 7) // 8 if fc == 1 else 5 + 2 * n
            if len(self.mb_rx) >= want or t - sent > MB_TIMEOUT_MS:
                r = bytes(self.mb_rx[:want])
                ok = (len(r) == want and r[1] == fc
                      and struct.unpack("<H", r[-2:])[0] == crc16(r[:-2]))
                emit("mb", fc=fc, reg=reg, d=r[3:-2].hex() if ok else None)
                self.mb_wait = None
                self.mb_rx.clear()
        if self.mb_wait is None and t >= self.mb_next:
            fc, reg, n = MB_REQUESTS[self.mb_i % len(MB_REQUESTS)]
            self.mb_i += 1
            self.mb_rx.clear()
            self.uc.ctl_uart_rx_push(UART4, mb_request(fc, reg, n))
            self.uc.ctl_uart_set_idle(UART4)
            self.mb_wait = (fc, reg, n, t)
            self.mb_next = t + self.mb_period / len(MB_REQUESTS)


def take(argv, opt, default=None):
    if opt in argv:
        i = argv.index(opt)
        v = argv[i + 1]
        del argv[i:i + 2]
        return v
    return default


def main():
    argv = sys.argv[1:]
    cfg = take(argv, "--print-config")
    if cfg:
        # The config page the emulator writes to 0x0803E000 for CONFIG, hex
        # (fault_scenarios.py compares it with the factory defaults)
        import seplos_emu
        print(seplos_emu.build_flash_config(seplos_emu.load_bms_config(cfg)).hex())
        return
    events = take(argv, "--events")
    if not events:
        sys.exit("--events PATH is required")
    faults = take(argv, "--faults", "[]")
    FAULTS.plan = json.load(open(faults)) if os.path.exists(faults) else json.loads(faults)
    mb_period = float(take(argv, "--modbus-period", "200"))
    ka = take(argv, "--keepalive")
    keepalive = tuple(float(x) for x in ka.split(":")) if ka else None

    import seplos_emu
    import bxcan
    STATE["out"] = open(events, "a")

    orig_init = seplos_emu.SeplosEmulator.__init__

    def emu_init(self, *a, **kw):
        orig_init(self, *a, **kw)
        STATE["emu"] = self

    seplos_emu.SeplosEmulator.__init__ = emu_init
    orig_tx = bxcan.BxCan._log_tx

    def log_tx(self, tir_offset):
        orig_tx(self, tir_offset)
        if self.name == "CAN2":
            fid, data = self.tx_log[-1]
            emit("can", id=fid, d=bytes(data).hex())

    bxcan.BxCan._log_tx = log_tx
    install_fault_hooks(seplos_emu)
    install_pin_hook(seplos_emu)
    seplos_emu.ModbusDisplayLink = lambda *a, **kw: Probe(*a, mb_period=mb_period, keepalive=keepalive, **kw)
    sys.argv = [sys.argv[0]] + argv
    try:
        seplos_emu.main()
    finally:
        STATE["out"].flush()


if __name__ == "__main__":
    main()
