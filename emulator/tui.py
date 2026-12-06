"""
Seplos BMS Emulator TUI — Three-column terminal UI.

Column 1 (SCENARIO):  Injected sensor values, EEPROM state, config
Column 2 (MODBUS/LCD): Firmware output via Modbus registers, LED, temps
Column 3 (CAN BUS):    Decoded Pylon CAN frames + raw log
Bottom:                 OCV/SOC chart + timing info
"""

from textual.app import App, ComposeResult
from textual.widgets import Static, Header, Footer, Label
from textual.containers import Horizontal, Vertical, VerticalScroll
from display import DisplayBackend

import time


# =============================================================================
# Column 1: SCENARIO — what we inject
# =============================================================================

class ScenarioStatus(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.label = 'Idle'

    def render(self):
        return f"  [bold yellow]▶ {self.label}[/]"


class InjectedCells(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.cells = []

    def render(self):
        if not self.cells:
            return "  [dim]no data[/]"
        lines = []
        for i, mv in enumerate(self.cells):
            bar_len = max(0, min(16, (mv - 2500) // 62))
            bar = "█" * bar_len + "░" * (16 - bar_len)
            color = "green" if 3000 < mv < 3600 else ("red" if mv < 2800 or mv > 3650 else "yellow")
            lines.append(f" C{i+1:<2d} [{color}]{bar}[/] {mv}")
        return "\n".join(lines)


class InjectedPackInfo(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.current = 0
        self.soc = 0

    def render(self):
        return (f"  Current [bold]{self.current / 100:.1f}[/] A   "
                f"SOC [bold]{self.soc / 10:.1f}[/] %")


class InjectedTemps(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.temps = {}

    def render(self):
        t = self.temps
        if not t:
            return "  [dim]no data[/]"
        cell = t.get('cell', [])
        parts = [f"T{i+1}={c/10:.1f}°C" for i, c in enumerate(cell)]
        mos = t.get('mosfet', 0)
        amb = t.get('ambient', 0)
        return (f"  {' '.join(parts)}\n"
                f"  MOS={mos/10:.1f}°C  AMB={amb/10:.1f}°C")


class EEPROMState(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.state = {}

    def render(self):
        s = self.state
        if not s:
            return "  [dim]no data[/]"
        return (f"  SOC={s.get('soc_stored', 0)/10:.0f}%  "
                f"Cap={s.get('remaining_wh', 0)}/{s.get('full_capacity_wh', 0)}Wh  "
                f"Cyc={s.get('cycle_count', 0)}")


class ConfigInfo(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.config = {}

    def render(self):
        c = self.config
        if not c:
            return "  [dim]no data[/]"
        scale = c.get('capacity_scale', 1.0)
        scale_str = f"  [yellow]Cap×{scale}[/]" if scale != 1.0 else ""
        return (f"  {c.get('cells_in_series', '?')}S  "
                f"Type={'LFP' if c.get('battery_type', 0) == 0 else 'Li-ion'}  "
                f"{c.get('rated_capacity_ah', '?')}Ah{scale_str}\n"
                f"  OVP={c.get('cell_ov_threshold', 0)}  "
                f"UVP={c.get('cell_uv_threshold', 0)}")


# =============================================================================
# Column 2: MODBUS / LCD — firmware output
# =============================================================================

class SeplosLcd(Static):
    """Seplos V2 ASCII LCD (UART5, 19200 baud, BMS addr 0x12).

    Shows what the LCD would see as a live Seplos V2 master:
      - Last command sent, current status
      - Decoded telemetry / version / config from the BMS
      - Request / response counters
    """

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.status = 'starting'
        self.last_cmd = None
        self.last_tx = b''
        self.last_rx = b''
        self.telemetry = {}
        self.version = {}
        self.config = {}
        self.stats = {}

    def render(self):
        cmd_map = {0x4F: 'O', 0x61: 'a', 0x62: 'b', 0x63: 'c'}
        cmd_name = {0x4F: 'PING', 0x61: 'TELEMETRY',
                    0x62: 'VERSION', 0x63: 'CONFIG'}
        cmd_ch = cmd_map.get(self.last_cmd, '-') if self.last_cmd else '-'
        cmd_nm = cmd_name.get(self.last_cmd, '') if self.last_cmd else ''

        stats = self.stats or {}
        req = stats.get('requests', 0)
        resp = stats.get('responses', 0)
        err = stats.get('errors', 0)
        to = stats.get('timeouts', 0)

        stat_color = 'green' if 'ok' in self.status else (
            'red' if 'error' in self.status or 'timeout' in self.status
            else 'yellow'
        )

        lines = [
            f"  [bold]LCD←→BMS[/]  UART5 19200bd  @0x12  "
            f"cmd=[cyan]{cmd_ch}[/] {cmd_nm}",
            f"  [{stat_color}]{self.status}[/]  "
            f"req=[bold]{req}[/] rx=[bold]{resp}[/] "
            f"err=[red]{err}[/] to=[yellow]{to}[/]",
        ]

        # Version line (compact)
        if self.version:
            v = self.version
            lines.append(f"  FW v{v.get('version_str', '?')}")

        # Telemetry line (compact, LCD-eye-view)
        if self.telemetry:
            t = self.telemetry
            pv = t.get('pack_v', 0)
            pi = t.get('pack_i', 0)
            soc = t.get('soc_pct', 0)
            maxv = t.get('max_cell_mv', 0)
            maxi = t.get('max_cell_idx', 0)
            minv = t.get('min_cell_mv', 0)
            mini = t.get('min_cell_idx', 0)
            chg = t.get('chg_a', 0)
            dchg = t.get('dchg_a', 0)
            rem = t.get('remaining_wh', 0)
            full = t.get('full_cap_wh', 0)
            cyc = t.get('cycle_count', 0)
            lines.append(
                f"  [bold]{pv:7.2f}[/] V  [bold]{pi:+7.2f}[/] A  "
                f"SOC [bold]{soc}[/]%  Cyc {cyc}"
            )
            lines.append(
                f"  Max C{maxi} {maxv}mV  Min C{mini} {minv}mV  "
                f"CCL={chg:.0f}A DCL={dchg:.0f}A  Cap {rem}/{full}Wh"
            )
            temps = t.get('temps_c', [])
            if temps:
                tparts = "  ".join(f"T{i+1}={c:.1f}°C" for i, c in enumerate(temps)
                                   if -50 < c < 150)
                if tparts:
                    lines.append(f"  {tparts}")

        # Config summary line
        if self.config:
            c = self.config
            lines.append(
                f"  [dim]Cfg {c.get('cell_count', '?')}S  "
                f"OVP={c.get('ovp_threshold_mv', 0)}/{c.get('ovp_release_mv', 0)}  "
                f"UVP={c.get('uvp_threshold_mv', 0)}/{c.get('uvp_release_mv', 0)}[/]"
            )

        # Raw frames (truncated hex) — useful for debugging wire format
        if self.last_tx:
            tx_hex = self.last_tx[:32].hex()
            tx_dots = '…' if len(self.last_tx) > 32 else ''
            lines.append(f"  [dim]TX: {tx_hex}{tx_dots}[/]")
        if self.last_rx:
            rx_hex = self.last_rx[:32].hex()
            rx_dots = '…' if len(self.last_rx) > 32 else ''
            lines.append(f"  [dim]RX: {rx_hex}{rx_dots}[/]")

        return "\n".join(lines)


class ModbusPackInfo(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.pack_v = 0.0
        self.pack_i = 0.0
        self.soc = 0.0

    def render(self):
        return (f"  [bold]{self.pack_v:7.2f}[/] V  [bold]{self.pack_i:7.2f}[/] A\n"
                f"  SOC [bold]{self.soc:5.1f}[/] %")


class LEDBar(Static):
    """LED bar from firmware GPIO. Pattern meanings:
    - 0x3F (all on): fault alarm — cell_alarm_flags active
    - 0x0F + OK: 4-bar SOC (100%), no faults
    - 0x0E + OK: 3-bar SOC (75%), no faults
    - bits 0-3: SOC level bars, bit4: warning, bit5: OK, bit6: BLE
    """
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.led_byte = 0

    def render(self):
        b = self.led_byte
        soc_bits = [(b >> i) & 1 for i in range(4)]
        blocks = "".join("█" if bit else "░" for bit in reversed(soc_bits))
        ok = " [green]OK[/]" if b & 0x20 else ""
        warn = " [yellow]⚠[/]" if b & 0x10 else ""
        # Fault alarm: warn bit set but OK bit NOT set
        if (b & 0x10) and not (b & 0x20):
            return f"  LED [{blocks}] [bold red]FAULT ALARM[/]"
        return f"  LED [{blocks}]{ok}{warn}"


class ModbusCells(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.cells = []

    def render(self):
        if not self.cells or all(c == 0 for c in self.cells):
            return "  [dim]no data[/]"
        lines = []
        for i, mv in enumerate(self.cells):
            if mv == 0:
                continue
            bar_len = max(0, min(16, (mv - 2500) // 62))
            bar = "█" * bar_len + "░" * (16 - bar_len)
            color = "green" if 3000 < mv < 3600 else ("red" if mv < 2800 or mv > 3650 else "yellow")
            lines.append(f" C{i+1:<2d} [{color}]{bar}[/] {mv}")
        return "\n".join(lines) if lines else "  [dim]no data[/]"


class ModbusTemps(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.temps = []

    def render(self):
        if not self.temps:
            return "  [dim]no data[/]"
        parts = [f"T{i+1}={t:.1f}°C" for i, t in enumerate(self.temps) if t > -200]
        return "  " + "  ".join(parts) if parts else "  [dim]no data[/]"


class ModbusLimits(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.lcd_data = {}

    def render(self):
        d = self.lcd_data
        cycles = d.get('cycle_count', 0)
        remaining = d.get('remaining_wh', 0)
        full_cap = d.get('full_cap_wh', 0)
        chg = d.get('charge_limit', 0) / 100
        dchg = d.get('discharge_limit', 0) / 100
        max_v = d.get('max_cell_v', 0)
        max_i = d.get('max_cell_idx', 0)
        min_v = d.get('min_cell_v', 0)
        min_i = d.get('min_cell_idx', 0)
        return (f"  CHG={chg:.0f}A  DCHG={dchg:.0f}A\n"
                f"  Cap {remaining}/{full_cap}Wh  Cyc={cycles}\n"
                f"  Max=C{max_i} {max_v}mV  Min=C{min_i} {min_v}mV")


class ModbusFaults(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.faults = (0, 0)
        self.mosfet = 0
        self.flags = 0

    def render(self):
        f1, f2 = self.faults if isinstance(self.faults, tuple) and len(self.faults) == 2 else (0, 0)
        fc = "red" if f1 or f2 else "green"
        mos = []
        if self.mosfet & 0x02: mos.append("[green]CHG[/]")
        if self.mosfet & 0x04: mos.append("[green]DCHG[/]")
        if self.mosfet & 0x10: mos.append("[red]OFF[/]")
        if self.mosfet & 0x40: mos.append("[yellow]PRE[/]")
        mos_str = " ".join(mos) if mos else "[dim]idle[/]"
        return (f"  MOS 0x{self.mosfet:02X} {mos_str}\n"
                f"  Flt [{fc}]0x{f1:02X}/0x{f2:02X}[/]  Flg 0x{self.flags:02X}")


class ModbusConfig(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.lcd_config = {}

    def render(self):
        c = self.lcd_config
        if not c:
            return "  [dim]no config[/]"
        return (f"  {c.get('cell_count', '?')}S {c.get('rated_capacity_ah', '?')}Ah  "
                f"FW={c.get('fw_version', '?')}\n"
                f"  OVP={c.get('ovp_mv', 0)}  UVP={c.get('uvp_mv', 0)}  "
                f"{c.get('protocol_name', '?')}")


# =============================================================================
# Column 3: CAN BUS — what the inverter sees
# =============================================================================

class CANDecoded(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.decoded = {}

    def render(self):
        d = self.decoded
        if not d:
            return "  [dim]waiting for CAN frames...[/]"
        lines = []
        if 'pack_v' in d:
            lines.append(f"  [bold]{d['pack_v']:.2f}[/] V  [bold]{d.get('pack_i', 0):.1f}[/] A")
        if 'soc' in d:
            lines.append(f"  SOC [bold]{d['soc']}[/] %  SOH {d.get('soh', 0)} %")
        if 'cvl' in d:
            lines.append(f"  CVL={d['cvl']:.1f}V  DVL={d.get('dvl', 0):.1f}V")
            lines.append(f"  CCL={d.get('ccl', 0):.1f}A  DCL={d.get('dcl', 0):.1f}A")
        if 'protection' in d:
            prot = d['protection']
            alm = d.get('alarms', [])
            if prot:
                lines.append(f"  Prot: [red]{' '.join(prot)}[/]")
            if alm:
                lines.append(f"  Alm:  [yellow]{' '.join(alm)}[/]")
            if not prot and not alm:
                lines.append("  [green]No faults[/]")
        if 'product' in d:
            lines.append(f"  [{d['product']}]")
        return "\n".join(lines) if lines else "  [dim]no data[/]"


class CANLog(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.frames = []

    def render(self):
        if not self.frames:
            return "  [dim]no frames[/]"
        lines = []
        # Show last N unique CAN IDs (dedup consecutive same-ID frames)
        seen = {}
        for bus, cid, data in self.frames[-12:]:
            seen[cid] = (bus, cid, data)
        for bus, cid, data in seen.values():
            lines.append(f"  [bold]0x{cid:03X}[/] {data.hex()}")
        return "\n".join(lines)


# =============================================================================
# Bottom: Graph + Timing
# =============================================================================

class TimingInfo(Static):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.vtime_ms = 0
        self.wall_time = 0.0
        self.sp = 0
        self.sram_used = 0

    def render(self):
        ratio = self.vtime_ms / (self.wall_time * 1000) if self.wall_time > 0 else 0
        sp = self.sp
        # Stack grows down from top of SRAM (0x20010000 for 64KB)
        sram_total = 0x10000  # 64KB
        stack_used = 0x20000000 + sram_total - sp if sp > 0x20000000 else 0
        sram_used = self.sram_used
        sram_free = sram_total - sram_used if sram_used < sram_total else 0
        color = "green" if sram_free > 4096 else ("yellow" if sram_free > 1024 else "red")
        return (f"  vtime [bold]{self.vtime_ms}[/] ms   "
                f"wall [bold]{self.wall_time:.0f}[/] s   "
                f"ratio [bold]{ratio:.3f}[/]x   "
                f"SRAM [{color}]{sram_used//1024}[/]/{sram_total//1024}KB   "
                f"stack [bold]{stack_used//1024}[/]KB   "
                f"free [{color}]{sram_free//1024}[/]KB")


class ConsoleLog(Static):
    """Console output — RTT/defmt messages from the firmware."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.lines = []
        self.max_lines = 50

    def add_line(self, text):
        self.lines.append(text)
        if len(self.lines) > self.max_lines:
            self.lines = self.lines[-self.max_lines:]

    def render(self):
        if not self.lines:
            return "  [dim]No console output[/]"
        # Show last N lines that fit
        visible = self.lines[-12:]
        return "\n".join(f"  {line}" for line in visible)


class OCVSOCChart(Static):
    """OCV vs SOC tracking chart."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.history = []
        self.max_points = 60

    def add_point(self, soc, avg_cell_mv):
        self.history.append((soc, avg_cell_mv))
        if len(self.history) > self.max_points:
            self.history = self.history[-self.max_points:]

    REF_CURVE = [(0, 2800), (5, 2950), (10, 3050), (20, 3200), (30, 3250),
                 (50, 3280), (70, 3300), (80, 3320), (90, 3350), (95, 3400),
                 (100, 3450)]

    def _ref_voltage(self, soc):
        for i in range(len(self.REF_CURVE) - 1):
            s0, v0 = self.REF_CURVE[i]
            s1, v1 = self.REF_CURVE[i + 1]
            if s0 <= soc <= s1:
                t = (soc - s0) / (s1 - s0) if s1 != s0 else 0
                return v0 + t * (v1 - v0)
        return self.REF_CURVE[-1][1]

    def render(self):
        if len(self.history) < 2:
            return "  OCV/SOC  [dim]collecting data...[/]"
        W, H = 50, 6
        v_min, v_max = 2700, 3500
        chart = [[' '] * W for _ in range(H)]
        def plot(soc, mv, ch):
            x = max(0, min(W - 1, int(soc * (W - 1) / 100)))
            y = max(0, min(H - 1, int((mv - v_min) / (v_max - v_min) * (H - 1))))
            chart[H - 1 - y][x] = ch
        for soc in range(0, 101, 2):
            plot(soc, self._ref_voltage(soc), '·')
        for i, (soc, mv) in enumerate(self.history):
            ch = '●' if len(self.history) - i <= 3 else '○'
            plot(soc, mv, ch)
        soc, mv = self.history[-1]
        plot(soc, mv, '◆')
        ref_mv = self._ref_voltage(soc)
        delta = mv - ref_mv
        dc = "green" if abs(delta) < 20 else ("yellow" if abs(delta) < 50 else "red")
        lines = ["  [dim]· ref  ○ hist  [bold]◆[/bold] now[/]"]
        for row in chart:
            lines.append("  " + "".join(row))
        lines.append(f"  {soc:.0f}% @ {mv}mV  Ref:{ref_mv:.0f}  Δ [{dc}]{delta:+.0f}mV[/]")
        return "\n".join(lines)


# =============================================================================
# TUIDisplay — thread-safe data store
# =============================================================================

class TUIDisplay(DisplayBackend):
    """Textual TUI display backend — thread-safe data store."""

    def __init__(self):
        self.led_byte = 0
        self.pack_v = 0.0
        self.pack_i = 0.0
        self.soc = 0.0
        self.cells = []
        self.temps = []
        self.faults = (0, 0)
        self.mosfet = 0
        self.flags = 0
        self.can_frames = []
        self.uart_frames = {}
        self.vtime_ms = 0
        self.wall_time = 0.0
        self.lcd_data = {}
        self.lcd_config = {}
        # Column 1: Injected values
        self.injected_cells = []
        self.injected_current = 0
        self.injected_soc = 0
        self.injected_temps = {}
        self.eeprom_state = {}
        self.config_snapshot = {}
        self.scenario_label = ''
        # Column 3: CAN decoded
        self.can_decoded = {}
        # Console: RTT/defmt output
        self.console_lines = []
        # Seplos V2 LCD (UART5) — live conversation with firmware as master
        self.seplos_lcd_status = 'starting'
        self.seplos_lcd_last_cmd = None
        self.seplos_lcd_last_tx = b''
        self.seplos_lcd_last_rx = b''
        self.seplos_lcd_telemetry = {}
        self.seplos_lcd_version = {}
        self.seplos_lcd_config = {}
        self.seplos_lcd_stats = {}

    def update_leds(self, led_byte):
        self.led_byte = led_byte

    def update_telemetry(self, pack_v, pack_i, soc, cells, temps,
                         faults, mosfet, flags):
        self.pack_v = pack_v
        self.pack_i = pack_i
        self.soc = soc
        self.cells = list(cells)
        self.temps = list(temps)
        self.faults = faults
        self.mosfet = mosfet
        self.flags = flags

    def update_can_frame(self, bus_name, can_id, data):
        self.can_frames.append((bus_name, can_id, data))
        if len(self.can_frames) > 20:
            self.can_frames = self.can_frames[-20:]

    def update_uart_frame(self, port_name, data):
        self.uart_frames[port_name] = data

    def render(self):
        pass  # TUI polls on its own timer


# =============================================================================
# Main App — Three-column layout
# =============================================================================

class BMS_TUI(App):
    """Seplos BMS Emulator TUI — three-column layout."""

    CSS = """
    Screen { layout: vertical; }
    #columns { height: 1fr; layout: horizontal; }

    #col-scenario { width: 1fr; border-right: solid $accent; }
    #col-modbus   { width: 1fr; border-right: solid $accent; }
    #col-can      { width: 1fr; }

    .col-title { height: 1; text-style: bold; background: $accent; color: $text; }
    .sec-label { height: 1; color: $text-muted; text-style: italic; }

    #inj-cells { height: 16; }
    #mb-cells  { height: 16; }
    #seplos-lcd { height: 10; }
    #inj-temps { height: 3; }
    #mb-limits { height: 3; }
    #mb-faults { height: 2; }
    #mb-config { height: 2; }
    #inj-pack  { height: 1; }
    #eeprom-state { height: 1; }
    #config-info { height: 2; }
    #can-decoded { height: 10; }

    #bottom { height: 14; border-top: solid $accent; layout: horizontal; }
    #bottom-left { width: 1fr; border-right: solid $accent; }
    #bottom-right { width: 1fr; }
    #timing { height: 1; }
    #ocv-chart { height: 1fr; }
    #console-log { height: 1fr; }
    .bottom-title { height: 1; color: $text-muted; text-style: italic; }

    Static { padding: 0 1; }
    """

    BINDINGS = [("q", "quit", "Quit")]

    def __init__(self, bms_display: TUIDisplay):
        super().__init__()
        self.bms_display = bms_display

    def compose(self) -> ComposeResult:
        yield Header(show_clock=True)
        with Horizontal(id="columns"):
            # Column 1: SCENARIO
            with VerticalScroll(id="col-scenario"):
                yield Label(" SCENARIO", classes="col-title")
                yield ScenarioStatus(id="scenario-status")
                yield Label(" Cells (injected)", classes="sec-label")
                yield InjectedCells(id="inj-cells")
                yield Label(" Pack / SOC", classes="sec-label")
                yield InjectedPackInfo(id="inj-pack")
                yield Label(" Temperatures", classes="sec-label")
                yield InjectedTemps(id="inj-temps")
                yield Label(" EEPROM", classes="sec-label")
                yield EEPROMState(id="eeprom-state")
                yield Label(" Config", classes="sec-label")
                yield ConfigInfo(id="config-info")

            # Column 2: MODBUS / LCD
            with VerticalScroll(id="col-modbus"):
                yield Label(" MODBUS / LCD", classes="col-title")
                # Seplos V2 LCD conversation at TOP — authoritative C
                # firmware path over UART5 at 19200 baud.
                yield Label(" Seplos LCD (UART5)", classes="sec-label")
                yield SeplosLcd(id="seplos-lcd")
                yield LEDBar(id="led-bar")
                yield ModbusPackInfo(id="mb-pack")
                yield Label(" Cells (firmware)", classes="sec-label")
                yield ModbusCells(id="mb-cells")
                yield Label(" Temperatures", classes="sec-label")
                yield ModbusTemps(id="mb-temps")
                yield Label(" Limits / Capacity", classes="sec-label")
                yield ModbusLimits(id="mb-limits")
                yield Label(" MOSFET / Faults", classes="sec-label")
                yield ModbusFaults(id="mb-faults")
                yield Label(" Config readback", classes="sec-label")
                yield ModbusConfig(id="mb-config")

            # Column 3: CAN BUS
            with VerticalScroll(id="col-can"):
                yield Label(" CAN BUS", classes="col-title")
                yield CANDecoded(id="can-decoded")
                yield Label(" Raw Frames", classes="sec-label")
                yield CANLog(id="can-log")

        # Bottom: OCV/SOC chart (left) + Console (right)
        with Horizontal(id="bottom"):
            with Vertical(id="bottom-left"):
                yield OCVSOCChart(id="ocv-chart")
                yield TimingInfo(id="timing")
            with Vertical(id="bottom-right"):
                yield Label(" Console (RTT/defmt)", classes="bottom-title")
                yield ConsoleLog(id="console-log")
        yield Footer()

    def on_mount(self):
        self.title = "Seplos BMS Emulator"
        self.sub_title = "SCENARIO | MODBUS | CAN"
        self.set_interval(0.5, self._poll_display)

    def _poll_display(self):
        """Poll the display backend and push data to all widgets."""
        d = self.bms_display

        # --- Column 1: SCENARIO ---
        w = self.query_one("#scenario-status", ScenarioStatus)
        w.label = d.scenario_label or 'Idle'
        w.refresh()

        w = self.query_one("#inj-cells", InjectedCells)
        w.cells = list(d.injected_cells) if d.injected_cells else list(d.cells)
        w.refresh()

        w = self.query_one("#inj-pack", InjectedPackInfo)
        w.current = d.injected_current
        w.soc = d.injected_soc
        w.refresh()

        w = self.query_one("#inj-temps", InjectedTemps)
        w.temps = dict(d.injected_temps) if d.injected_temps else {}
        w.refresh()

        w = self.query_one("#eeprom-state", EEPROMState)
        w.state = dict(d.eeprom_state) if d.eeprom_state else {}
        w.refresh()

        w = self.query_one("#config-info", ConfigInfo)
        w.config = dict(d.config_snapshot) if d.config_snapshot else {}
        w.refresh()

        # --- Column 2: MODBUS / LCD ---
        w = self.query_one("#seplos-lcd", SeplosLcd)
        w.status = getattr(d, 'seplos_lcd_status', 'idle')
        w.last_cmd = getattr(d, 'seplos_lcd_last_cmd', None)
        w.last_tx = getattr(d, 'seplos_lcd_last_tx', b'')
        w.last_rx = getattr(d, 'seplos_lcd_last_rx', b'')
        w.telemetry = dict(getattr(d, 'seplos_lcd_telemetry', {}) or {})
        w.version = dict(getattr(d, 'seplos_lcd_version', {}) or {})
        w.config = dict(getattr(d, 'seplos_lcd_config', {}) or {})
        w.stats = dict(getattr(d, 'seplos_lcd_stats', {}) or {})
        w.refresh()

        w = self.query_one("#led-bar", LEDBar)
        w.led_byte = d.led_byte
        w.refresh()

        lcd = d.lcd_data if d.lcd_data else {}

        w = self.query_one("#mb-pack", ModbusPackInfo)
        w.pack_v = lcd.get('pack_v', 0)
        w.pack_i = lcd.get('pack_i', 0)
        w.soc = lcd.get('soc', 0)
        w.refresh()

        w = self.query_one("#mb-cells", ModbusCells)
        w.cells = list(d.cells)
        w.refresh()

        w = self.query_one("#mb-temps", ModbusTemps)
        w.temps = list(d.temps)
        w.refresh()

        w = self.query_one("#mb-limits", ModbusLimits)
        w.lcd_data = dict(lcd)
        w.refresh()

        w = self.query_one("#mb-faults", ModbusFaults)
        w.faults = d.faults
        w.mosfet = d.mosfet
        w.flags = d.flags
        w.refresh()

        w = self.query_one("#mb-config", ModbusConfig)
        w.lcd_config = dict(d.lcd_config) if d.lcd_config else {}
        w.refresh()

        # --- Column 3: CAN BUS ---
        w = self.query_one("#can-decoded", CANDecoded)
        w.decoded = dict(d.can_decoded) if d.can_decoded else {}
        w.refresh()

        w = self.query_one("#can-log", CANLog)
        w.frames = list(d.can_frames)
        w.refresh()

        # --- Bottom: Graph ---
        w = self.query_one("#ocv-chart", OCVSOCChart)
        if d.cells and d.soc is not None:
            avg_mv = sum(d.cells) // len(d.cells) if d.cells else 0
            if avg_mv > 0:
                w.add_point(d.soc, avg_mv)
        w.refresh()

        w = self.query_one("#timing", TimingInfo)
        w.vtime_ms = d.vtime_ms
        w.wall_time = d.wall_time
        w.sp = getattr(d, 'sp', 0)
        w.sram_used = getattr(d, 'sram_used', 0)
        w.refresh()

        # --- Console ---
        w = self.query_one("#console-log", ConsoleLog)
        for line in d.console_lines:
            w.add_line(line)
        d.console_lines = []
        w.refresh()
