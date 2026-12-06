"""
Seplos BMS Display Emulation

The BMS has two display subsystems:
1. LED Bar: 6 LEDs on GPIO (4 SOC level + warning + status)
2. External Display Module: UART5 telemetry (pack data, cell voltages, etc.)

This module provides:
- DisplayBackend: abstract interface for rendering
- CLIDisplay: terminal-based output (current implementation)
- Future: TUIDisplay using curses, rich, or similar
"""

import struct
import sys
import time
import logging

log = logging.getLogger("display")


# LED bar bit mapping (from compute_led_bar_pattern / set_led_gpio)
# Bits in the LED byte:
#   bit 0: PE6  = SOC LED 4 (highest, 80-100%)
#   bit 1: PC13 = SOC LED 3 (60-80%)
#   bit 2: PC14 = SOC LED 2 (40-60%)
#   bit 3: PC15 = SOC LED 1 (lowest, 0-20%)
#   bit 4: PE5  = Warning indicator
#   bit 5: PE4  = OK/status indicator
LED_SOC_BITS = [3, 2, 1, 0]  # bottom to top
LED_WARN_BIT = 4
LED_OK_BIT = 5

# GPIO pin to LED bit mapping
LED_GPIO_MAP = {
    # (port, pin_bit): led_bit
    ('E', 0x40): 0,   # PE6 → SOC 4
    ('C', 0x2000): 1, # PC13 → SOC 3
    ('C', 0x4000): 2, # PC14 → SOC 2
    ('C', 0x8000): 3, # PC15 → SOC 1
    ('E', 0x20): 4,   # PE5 → Warning
    ('E', 0x10): 5,   # PE4 → OK
}


class DisplayBackend:
    """Abstract display backend. Subclass for different output targets."""

    scenario_label = ""  # Set by emulator when scenario is active

    def update_leds(self, led_byte):
        """Update LED bar state. led_byte bits: see LED_*_BIT constants."""
        pass

    def update_telemetry(self, pack_v, pack_i, soc, cells, temps,
                         faults, mosfet, flags):
        """Update BMS telemetry data."""
        pass

    def update_uart_frame(self, port_name, data):
        """Raw UART frame received from firmware."""
        pass

    def update_can_frame(self, bus_name, can_id, data):
        """CAN frame transmitted by firmware."""
        pass

    def render(self):
        """Render the display to the output target. Called periodically."""
        pass


class CLIDisplay(DisplayBackend):
    """Terminal-based BMS display output.

    Renders the LED bar and telemetry data to stdout.
    Designed for easy replacement with a TUI backend.
    """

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
        self.uart_frames = {}  # port -> last frame
        self.vtime_ms = 0
        self.wall_time = 0.0
        self.lcd_data = {}
        self.lcd_config = {}
        self.console_lines = []
        self._last_render = 0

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
        if len(self.can_frames) > 10:
            self.can_frames = self.can_frames[-10:]

    def update_uart_frame(self, port_name, data):
        self.uart_frames[port_name] = data

    def _render_led_bar(self):
        """Render the 6-LED bar as text."""
        soc_chars = []
        for bit_idx in LED_SOC_BITS:  # bottom to top
            if self.led_byte & (1 << bit_idx):
                soc_chars.append('\u2588')  # full block
            else:
                soc_chars.append('\u2591')  # light shade
        soc_bar = ''.join(reversed(soc_chars))  # display top to bottom

        warn = '*' if self.led_byte & (1 << LED_WARN_BIT) else ' '
        ok = 'OK' if self.led_byte & (1 << LED_OK_BIT) else '  '

        return f"[{soc_bar}] {ok}{warn}"

    def render(self):
        """Render status to stdout as plain text (no ANSI codes)."""
        now = time.time()
        if now - self._last_render < 2.0:
            return  # Rate limit (slower for scrolling output)
        self._last_render = now

        led = self._render_led_bar()

        f1, f2 = self.faults
        cell_str = ' '.join(f'{c}' for c in self.cells) if self.cells else ''
        temp_str = ' '.join(f'{t:.1f}' for t in self.temps) if self.temps else ''

        print(f"[{self.vtime_ms}ms] LED:{led}  "
              f"{self.pack_v:.1f}V {self.pack_i:.2f}A SOC={self.soc:.1f}%  "
              f"MOSFET=0x{self.mosfet:02X} F=0x{f1:02X}/0x{f2:02X}")
        if cell_str:
            print(f"  Cells: {cell_str} mV")
        if temp_str:
            print(f"  Temps: {temp_str} C")

        # CAN TX
        for bus, cid, data in self.can_frames[-3:]:
            print(f"  CAN {bus} 0x{cid:03X} [{len(data)}] {data.hex()}")

        # RTT/defmt console
        new_lines = self.console_lines[:]
        self.console_lines = []
        for line in new_lines:
            print(f"  RTT: {line}")


class LEDBarTracker:
    """Tracks LED bar state from GPIO pin changes.

    Call update() when GPIOE or GPIOC ODR changes.
    Reads the current pin state and maps to the 6-bit LED byte.
    """

    def __init__(self, gpio_ports):
        """gpio_ports: dict of {'E': GPIO_instance, 'C': GPIO_instance}"""
        self.gpio = gpio_ports
        self.led_byte = 0
        self._stable = 0       # last stable pattern
        self._candidate = 0    # current candidate pattern
        self._count = 0        # consecutive times candidate seen

    def update(self):
        """Read current GPIO state and compute LED byte.

        Debounces to avoid catching the firmware's blink toggle mid-cycle.
        The firmware blinks by toggling GPIOs between pattern and
        (pattern & ~blink_mask). We hold the higher (more bits set)
        pattern as the stable reading, since the full pattern is the
        intended display state.
        """
        led = 0
        for (port, pin_bit), led_bit in LED_GPIO_MAP.items():
            if port in self.gpio:
                odr = self.gpio[port].regs[0x0C]  # ODR
                if odr & pin_bit:
                    led |= (1 << led_bit)
        # Debounce: keep the pattern with more bits set (full pattern, not blink-off phase)
        if led == self._candidate:
            self._count += 1
        else:
            self._candidate = led
            self._count = 1
        # Accept after 2 consecutive reads, or if it has more bits than current stable
        if self._count >= 2 or bin(led).count('1') > bin(self._stable).count('1'):
            self._stable = led
        self.led_byte = self._stable
        return self._stable


def read_bms_telemetry(uc, rt_addr):
    """Read BMS telemetry from runtime state struct in emulator memory.

    Returns dict with pack_v, pack_i, soc, cells, temps, faults, mosfet, flags.
    """
    try:
        data = bytes(uc.mem_read(rt_addr, 0xE0))
    except Exception:
        return None

    pack_v = struct.unpack_from('<H', data, 0x00)[0] / 100.0
    pack_i = struct.unpack_from('<h', data, 0x02)[0] / 100.0
    soc = struct.unpack_from('<h', data, 0x0A)[0] / 10.0

    cells = [struct.unpack_from('<H', data, 0x24 + i * 2)[0] for i in range(16)]
    temps = []
    for i in range(4):
        kt = struct.unpack_from('<h', data, 0xBE + i * 2)[0]
        temps.append((kt - 2731) / 10.0)

    faults = (data[0x61], data[0x62])
    mosfet = data[0x67]
    flags = data[0xDC]

    return dict(pack_v=pack_v, pack_i=pack_i, soc=soc, cells=cells,
                temps=temps, faults=faults, mosfet=mosfet, flags=flags)


# =============================================================================
# Seplos V2 ASCII Protocol Parser
# =============================================================================

class SeplosV2Parser:
    """Parses Seplos V2 ASCII frames from a UART byte stream.

    Frame format:
        ~ VER ADR CMD PAD LENCHK DATA... CHKSUM CR
        7E 20  XX  46  00  LLLL  HH..HH  CCCC  0D

    All fields except start/end bytes are hex ASCII.
    """

    def __init__(self):
        self.buf = bytearray()
        self.frames = []  # completed parsed frames

    def feed(self, data):
        """Feed raw UART bytes. Returns list of parsed telemetry dicts."""
        self.buf.extend(data)
        results = []

        while True:
            # Find frame start
            start = self.buf.find(0x7E)
            if start < 0:
                self.buf.clear()
                break
            if start > 0:
                self.buf = self.buf[start:]

            # Find frame end
            end = self.buf.find(0x0D, 1)
            if end < 0:
                break  # incomplete frame

            frame = bytes(self.buf[1:end])  # between ~ and CR
            self.buf = self.buf[end + 1:]

            parsed = self._parse_frame(frame)
            if parsed:
                results.append(parsed)

        return results

    def _parse_frame(self, frame):
        """Parse a single Seplos V2 ASCII frame (without ~ and CR)."""
        try:
            ascii_str = frame.decode('ascii')
        except UnicodeDecodeError:
            return None

        if len(ascii_str) < 12:
            return None

        ver = ascii_str[0:2]
        adr = ascii_str[2:4]
        cmd = ascii_str[4:6]
        # pad = ascii_str[6:8]
        len_chk = ascii_str[8:12]

        # Data length from length field (lower 12 bits)
        try:
            data_len = int(len_chk, 16) & 0x0FFF
        except ValueError:
            return None

        data_hex = ascii_str[12:12 + data_len]
        if len(data_hex) < data_len:
            return None

        # Convert hex ASCII pairs to bytes
        try:
            data_bytes = bytes.fromhex(data_hex)
        except ValueError:
            return None

        return {
            'ver': ver,
            'addr': adr,
            'cmd': cmd,
            'data': data_bytes,
            'raw': ascii_str,
        }


def parse_seplos_telemetry(frame_data):
    """Extract BMS telemetry from a Seplos V2 data payload.

    The payload from command '46' contains:
    - Pack voltage (u16 BE, ×10mV → ×0.01V)
    - Pack current (s16 BE, ×10mA → ×0.01A)
    - Remaining capacity (u16 BE, Wh)
    - Full capacity (u16 BE, Wh)
    - Cycle count (u16 BE)
    - SOC (u16 BE, ×0.1%)
    - Cell count (u8)
    - Cell voltages (u16 BE each, mV)
    - Temp count (u8)
    - Temperatures (u16 BE each, Kelvin×10)
    - Current limit info
    - Alarm/protection flags
    """
    if len(frame_data) < 14:
        return None

    try:
        off = 0
        pack_v = struct.unpack_from('>H', frame_data, off)[0]; off += 2
        pack_i = struct.unpack_from('>h', frame_data, off)[0]; off += 2
        remain_wh = struct.unpack_from('>H', frame_data, off)[0]; off += 2
        full_wh = struct.unpack_from('>H', frame_data, off)[0]; off += 2
        cycles = struct.unpack_from('>H', frame_data, off)[0]; off += 2
        soc = struct.unpack_from('>H', frame_data, off)[0]; off += 2

        if off >= len(frame_data):
            return dict(pack_v=pack_v / 100, pack_i=pack_i / 100,
                        soc=soc / 10, cells=[], temps=[],
                        faults=(0, 0), mosfet=0, flags=0)

        cell_count = frame_data[off]; off += 1
        cells = []
        for _ in range(min(cell_count, 16)):
            if off + 2 > len(frame_data):
                break
            cells.append(struct.unpack_from('>H', frame_data, off)[0])
            off += 2

        temps = []
        if off < len(frame_data):
            temp_count = frame_data[off]; off += 1
            for _ in range(min(temp_count, 8)):
                if off + 2 > len(frame_data):
                    break
                kt = struct.unpack_from('>H', frame_data, off)[0]
                temps.append((kt - 2731) / 10.0)
                off += 2

        # Remaining bytes: current limits, alarm flags
        faults = (0, 0)
        mosfet = 0
        if off + 6 <= len(frame_data):
            # Skip charge/discharge current limits (4 bytes)
            off += 4
            faults = (frame_data[off], frame_data[off + 1] if off + 1 < len(frame_data) else 0)
            off += 2
        if off < len(frame_data):
            mosfet = frame_data[off]

        return dict(
            pack_v=pack_v / 100, pack_i=pack_i / 100, soc=soc / 10,
            cells=cells, temps=temps, faults=faults, mosfet=mosfet, flags=0,
        )
    except (struct.error, IndexError):
        return None


# =============================================================================
# Modbus RTU Master — reads BMS telemetry over RS485 (UART4)
# =============================================================================

def modbus_crc16(data):
    """Standard Modbus CRC-16."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def modbus_read_request(slave_addr, func_code, reg_addr, reg_count):
    """Build a Modbus RTU read request frame."""
    pdu = struct.pack('>BBHH', slave_addr, func_code, reg_addr, reg_count)
    crc = modbus_crc16(pdu)
    return pdu + struct.pack('<H', crc)


def parse_modbus_response(data):
    """Parse a Modbus RTU response. Returns (addr, fc, payload) or None."""
    if len(data) < 5:
        return None
    addr = data[0]
    fc = data[1]

    if fc & 0x80:  # Error response
        return (addr, fc, bytes([data[2]]))

    if fc in (0x01, 0x04):
        byte_count = data[2]
        if len(data) < 3 + byte_count + 2:
            return None
        payload = data[3:3 + byte_count]
        # Verify CRC
        crc_calc = modbus_crc16(data[:3 + byte_count])
        crc_recv = struct.unpack_from('<H', data, 3 + byte_count)[0]
        if crc_calc != crc_recv:
            return None
        return (addr, fc, payload)

    return None


class ModbusDisplayLink:
    """Connects a USART peripheral to a display backend via Modbus RTU.

    Acts as a Modbus master: periodically injects read requests into
    UART4's RX buffer and parses responses from the TX buffer. This
    is how a real Modbus master/display would communicate with the BMS.

    Register map:
        0x1000 (18 regs): pack summary (voltage, current, SOC, min/max)
        0x1100 (26 regs): cell voltages (16) + temperatures (10)
    """

    # Modbus register groups to poll
    # Register address: high byte = group, low byte = start register within group
    # 0x1100 layout from rt+0x24: 16 cells contiguous, then temps at higher offsets
    #   regs 0-15:  cell_voltages[0..15]  (rt+0x24..0x43)
    #   regs 16+:   ext fields (not cell temps — those are at rt+0xBE via NTC)
    POLLS = [
        (0x04, 0x1000, 18),   # Pack summary (V, I, SOC, limits, min/max)
        (0x04, 0x1100, 16),   # Cell voltages: all 16 cells
        (0x04, 0x1000, 18),   # Pack summary again
        (0x04, 0x1100, 16),   # Cells again
        (0x04, 0x1300, 18),   # Config: first 18 regs (cell voltage thresholds)
        (0x04, 0x1358, 6),    # Config: capacity (reg 88-93: 0xB0-0xBA)
        (0x04, 0x1360, 2),    # Config: battery_type at reg 96 (0xC0)
        (0x04, 0x1368, 2),    # Config: protocol index at reg 104 (0x68)
        (0x04, 0x2900, 10),   # Coulomb counting state
    ]

    # uart_context_t field offsets
    CTX_FRAME_LEN  = 0x02   # u16: total frame byte count
    CTX_TX_BUF     = 0x0A   # raw frame bytes (for CRC check)
    CTX_SLAVE_ADDR = 0xEA   # u8: slave address from frame
    CTX_FUNC_CODE  = 0xEB   # u8: function code
    CTX_REG_ADDR   = 0xEC   # u16: register address
    CTX_REG_COUNT  = 0xEE   # u16: register count
    CTX_CRC        = 0xF0   # u16: received CRC
    CTX_SIZE       = 0xF4   # sizeof(uart_context_t)
    CTX_FLAG       = 0xFF   # frame-complete flag (bit 1 = ready)

    def __init__(self, usart, display_backend, uc, ctx_addr, slave_addr=0x00,
                 uart_mode=False):
        """
        usart: USART peripheral model
        display_backend: DisplayBackend to push telemetry to
        uc: Unicorn engine instance (for direct RAM writes)
        ctx_addr: base address of uart_context_t in RAM (original firmware)
        slave_addr: Modbus slave address the BMS responds to
        uart_mode: if True, send/receive via USART rx_buf/tx_buf (Rust firmware)
        """
        self.usart = usart
        self.display = display_backend
        self.uc = uc
        self.ctx_addr = ctx_addr
        self.slave_addr = slave_addr
        self.uart_mode = uart_mode
        self.poll_index = 0
        self.tick_count = 0
        self.response_buf = bytearray()
        self._pending_fc = 0
        self._pending_reg = 0
        self._pending_count = 0

    def poll(self):
        """Called every emulator tick. Manages request/response cycle."""
        self.tick_count += 1

        if self.uart_mode:
            self._poll_uart()
        else:
            self._poll_ctx()

        # Send next request periodically (skip if still waiting for response).
        # UART mode (Rust/Embassy) has fewer ticks — poll every 2 ticks.
        interval = 2 if self.uart_mode else 200
        if self.tick_count % interval == 0 and not self._pending_fc:
            self._send_next_request()

    def _poll_uart(self):
        """UART-level polling: read response(s) from usart.tx_buf.

        May process multiple responses per call if they arrive in the
        same batch (e.g., firmware responds faster than emulator ticks).
        """
        tx = self.usart.tx_buf
        # Process all complete frames in the buffer
        while len(tx) >= 5:
            if not self._pending_fc:
                # No pending request — check if buffer has unsolicited data
                # (shouldn't happen, but drain to avoid stale buildup)
                if len(tx) >= 5 and tx[0] == self.slave_addr and not (tx[1] & 0x80):
                    byte_count = tx[2]
                    frame_len = 3 + byte_count + 2
                    if len(tx) >= frame_len:
                        del tx[:frame_len]  # Discard unsolicited response
                        continue
                break  # Can't parse without knowing what we're waiting for
            if tx[1] == self._pending_fc:
                byte_count = tx[2]
                frame_len = 3 + byte_count + 2
                if len(tx) >= frame_len:
                    response = bytes(tx[:frame_len])
                    del tx[:frame_len]
                    resp = parse_modbus_response(response)
                    if resp:
                        _, fc, payload = resp
                        self._handle_response(fc, payload)
                    self._pending_fc = 0
                    continue  # Try parsing next frame
                break  # Incomplete frame, wait for more data
            elif tx[1] & 0x80:
                # Error response
                if len(tx) >= 5:
                    del tx[:5]
                self._pending_fc = 0
                continue
            else:
                # Unexpected byte — skip one byte to resync
                del tx[:1]
                continue

    def _poll_ctx(self):
        """RAM context polling: original firmware uart_context_t."""
        ctx = self.ctx_addr
        flag = bytes(self.uc.mem_read(ctx + self.CTX_FLAG, 1))[0]
        if flag == 0 and self._pending_fc:
            hdr = bytes(self.uc.mem_read(ctx + self.CTX_TX_BUF, 3))
            resp_fc = hdr[1]
            if resp_fc == self._pending_fc:
                byte_count = hdr[2]
                if 0 < byte_count < 224:
                    frame_len = 3 + byte_count + 2
                    response = bytes(self.uc.mem_read(
                        ctx + self.CTX_TX_BUF, frame_len))
                    resp = parse_modbus_response(response)
                    if resp:
                        _, fc, payload = resp
                        self._handle_response(fc, payload)
                        log.debug(f"Modbus: reg 0x{self._pending_reg:04X} "
                                  f"→ {len(payload)}B")
            self._pending_fc = 0

    def _send_next_request(self):
        """Send a Modbus read request to the firmware."""
        fc, reg, count = self.POLLS[self.poll_index % len(self.POLLS)]
        self.poll_index += 1

        # Build the raw Modbus RTU frame
        frame = modbus_read_request(self.slave_addr, fc, reg, count)

        if self.uart_mode:
            # UART mode: inject bytes into USART rx_buf for Embassy to read
            self.usart.rx_buf.extend(frame)
            self._pending_fc = fc
            self._pending_reg = reg
            self._pending_count = count
            return

        crc = struct.unpack_from('<H', frame, 6)[0]
        ctx = self.ctx_addr
        uc = self.uc

        # RAM context mode: write directly to uart_context_t struct
        uc.mem_write(ctx + self.CTX_TX_BUF, frame)
        uc.mem_write(ctx + self.CTX_FRAME_LEN, struct.pack('<H', len(frame)))
        uc.mem_write(ctx + self.CTX_SLAVE_ADDR, bytes([self.slave_addr]))
        uc.mem_write(ctx + self.CTX_FUNC_CODE, bytes([fc]))
        uc.mem_write(ctx + self.CTX_REG_ADDR,
                     struct.pack('<H', reg))
        uc.mem_write(ctx + self.CTX_REG_COUNT,
                     struct.pack('<H', count))
        # Set received CRC
        uc.mem_write(ctx + self.CTX_CRC, struct.pack('<H', crc))
        # Set frame-complete flag (bit 1)
        uc.mem_write(ctx + self.CTX_FLAG, bytes([0x02]))

        self._pending_fc = fc
        self._pending_reg = reg
        self._pending_count = count

    def _handle_response(self, fc, payload):
        """Parse Modbus response and update display (additive merge)."""
        if fc & 0x80:
            return  # Error response

        d = self.display

        if self._pending_reg == 0x1000 and len(payload) >= 4:
            # Pack summary: BE u16 registers from bms_runtime_state_t
            # modbus_read_registers_be reads u16 at (base + index*2), byte-swaps to BE.
            # But the struct has some u32 fields that get split across two u16 reads,
            # so adjacent u16s may be swapped within a u32 word.
            n = len(payload) // 2
            regs = [struct.unpack_from('>H', payload, i*2)[0] for i in range(n)]
            # Same LE→BE swap: for each reg, low byte = config[even offset], high = config[odd]
            # struct layout: pack_voltage(u16), pack_current(i16), remaining_cap(u16), ...
            # But modbus_read_registers_be reads u16 at base+index*2, which on LE ARM
            # reads the two bytes at that address as-is, then byte-swaps for BE wire.
            # Register layout: bms_runtime_state_t offsets 0x00-0x23 as BE u16
            # Some regs are 0 when firmware hasn't computed them (pack_v, current)
            # Only update display fields from non-zero firmware values
            if n >= 1 and regs[0] > 0:
                d.pack_v = regs[0] / 100.0
            if n >= 2 and regs[1] != 0:
                d.pack_i = _s16(regs[1]) / 100.0
            if n >= 6 and regs[5] > 0:
                d.soc = regs[5] / 10.0
            d.faults = (0, 0)
            d.flags = 0

            if hasattr(d, 'lcd_data'):
                lcd = d.lcd_data
                # Register layout (bms_runtime_state_t, 18 BE u16 regs from rt+0x00):
                #  [0]  pack_voltage (10mV)        [9]  max_cell_temp (K×10)
                #  [1]  pack_current (10mA, signed) [10] charge_voltage_limit
                #  [2]  remaining_capacity_wh       [11] soc_percent_byte
                #  [3]  full_charge_capacity_wh     [12] (unused in this context)
                #  [4]  cycle_count                 [13] (unused)
                #  [5]  soc_permille                [14] cell_voltage_avg
                #  [6]  max_cell_voltage (mV)       [15] dchg_limit (from compute_limits)
                #  [7]  min_cell_voltage (mV)       [16] chg_limit (from compute_limits)
                #  [8]  current_raw                 [17] battery_voltage_soc_pct
                if n >= 1 and regs[0] > 0: lcd['pack_v'] = regs[0] / 100.0
                if n >= 2 and regs[1] != 0: lcd['pack_i'] = _s16(regs[1]) / 100.0
                if n >= 6 and regs[5] > 0: lcd['soc'] = regs[5] / 10.0
                if n > 2: lcd['remaining_wh'] = regs[2]
                if n > 3: lcd['full_cap_wh'] = regs[3]
                if n > 4: lcd['cycle_count'] = regs[4]
                # regs[6]/[7] = rt+0x0C/0x0E: firmware-computed max/min cell voltage.
                # These can be stale/wrong (e.g. 1000mV from voltage fault detection).
                # The 0x1100 cell handler computes min/max from actual cell data instead.
                if n > 16: lcd['charge_limit'] = regs[16]              # rt+0x20 unsigned
                if n > 15: lcd['discharge_limit'] = abs(_s16(regs[15]))  # rt+0x1E signed (negated)

        elif self._pending_reg == 0x1100 and len(payload) >= 4:
            # 0x1100: all 16 cells contiguous (regs 0-15 from rt+0x24)
            n_regs = len(payload) // 2
            n_cells = min(16, n_regs)
            cells = [struct.unpack_from('>H', payload, i*2)[0]
                     for i in range(n_cells)]
            active = [c for c in cells if c > 0]
            if active:
                d.cells = active

            # Min/max cell index for LCD panel
            if hasattr(d, 'lcd_data') and d.cells:
                active = [(i, v) for i, v in enumerate(d.cells) if v > 0]
                if active:
                    max_i, max_v = max(active, key=lambda x: x[1])
                    min_i, min_v = min(active, key=lambda x: x[1])
                    d.lcd_data.update({
                        'max_cell_v': max_v,
                        'max_cell_idx': max_i + 1,
                        'min_cell_v': min_v,
                        'min_cell_idx': min_i + 1,
                    })

        elif self._pending_reg == 0x1300 and len(payload) >= 4:
            # Config base registers. Each reg = 2 bytes from config struct.
            # Corrected layout (verified against factory defaults):
            #   reg[0]=+0x00 temp_sensor_count, reg[1]=+0x02 cells_in_series
            #   reg[10]=+0x14 cell_ov_alarm, reg[13]=+0x1A cell_ov_threshold (OVP)
            #   reg[14]=+0x1C cell_uv_alarm, reg[17]=+0x22 cell_uv_threshold (UVP)
            n = len(payload) // 2
            regs = [struct.unpack_from('>H', payload, i*2)[0] for i in range(n)]
            if not hasattr(d, 'lcd_config') or not isinstance(d.lcd_config, dict):
                d.lcd_config = {}
            cfg = d.lcd_config
            if n >= 2:
                cfg['cell_count'] = regs[1]       # config+0x02
            if n > 13: cfg['ovp_mv'] = regs[13]   # config+0x1A cell_ov_threshold
            if n > 17: cfg['uvp_mv'] = regs[17]   # config+0x22 cell_uv_threshold

        elif self._pending_reg == 0x1358 and len(payload) >= 4:
            # Config capacity: registers 88-93 (config+0xB0..0xBA)
            regs = [struct.unpack_from('>H', payload, i*2)[0] for i in range(len(payload)//2)]
            if not hasattr(d, 'lcd_config') or not isinstance(d.lcd_config, dict):
                d.lcd_config = {}
            # reg[0]=+0xB0 rated_capacity_ah100, reg[1]=+0xB2 charge_capacity_ah100
            if len(regs) >= 1:
                d.lcd_config['rated_capacity_ah'] = regs[0] // 100

        elif self._pending_reg == 0x1360 and len(payload) >= 2:
            # Config battery_type: register 96 (config+0xC0)
            val = struct.unpack_from('>H', payload, 0)[0]
            if not hasattr(d, 'lcd_config') or not isinstance(d.lcd_config, dict):
                d.lcd_config = {}
            d.lcd_config['battery_type'] = val

        elif self._pending_reg == 0x1368 and len(payload) >= 2:
            # Config protocol index: register 104 (0x68) within group 0x1300
            proto_idx = struct.unpack_from('>H', payload, 0)[0]
            if hasattr(d, 'lcd_config') and isinstance(d.lcd_config, dict):
                proto_names = [
                    "Pylon CAN", "Growatt", "Growatt LV", "Goodwe HYD",
                    "Studer SI8", "Victron CAN", "Studer", "SMA",
                    "Generic 5kW", "FH48", "Growatt SPF", "Generic 3kW",
                    "Deye/Sunsynk", "XZH-LCD", "Hengrui", "NPP-IMB",
                    "MUST/Victron 100k", "Yang GT10", "M500 series",
                    "Goodwe Pylon", "Pylon Generic",
                ]
                d.lcd_config['protocol_index'] = proto_idx
                d.lcd_config['protocol_name'] = (proto_names[proto_idx]
                                                 if proto_idx < len(proto_names)
                                                 else f"#{proto_idx}")

        elif self._pending_reg == 0x2900 and len(payload) >= 4:
            # Coulomb state: 10 big-endian u16 registers = coulomb_state_t
            regs = [_s16(struct.unpack_from('>H', payload, i*2)[0])
                    for i in range(min(10, len(payload) // 2))]
            if hasattr(d, 'lcd_data'):
                d.lcd_data.update({
                    'soc_coulomb': regs[9],        # [9] soc_permille
                    'charge_rate_ma': regs[0],     # [0] charge_rate_ma
                    'derating_factor': regs[6],    # [6] derating_factor
                })


class DisplayBusMaster(ModbusDisplayLink):
    """The board's LCD on the display bus (RS485 #2, USART2, 19200 8N1): a
    Modbus RTU master polling slave 0xE0, as on the real pack. The pack's
    own counts for that bus are about 594 requests, 594 replies and 5196
    received bytes per 60 s; C's RAM showed FC04 0x1000 / 0x1100 from it;
    one sample is an FC10 write of 0x151C (aerosol contact level) = 0x55AA.
    So: one request every 60/594 s of guest time, cycling FC04 0x1000 n=18,
    FC04 0x1100 n=26, FC04 0x1000 n=18, FC10 0x151C = 0x55AA (3 x 8 + 11
    bytes per 4 requests: 5197 per 594).

    Bytes go through the fork's C UART model at `base` (ctl_uart_rx_push,
    then IDLE as a line going quiet; replies from ctl_uart_tx_pop), and only
    while the firmware runs that UART at 19200 baud (`baud()`): otherwise
    they are lost, as on the wire. The emulator attaches it when config
    +0xDC bit1 ("LCD display") is set, the same for every firmware image.
    Replies to 0x1000 / 0x1100 also feed the display backend.
    """
    SLAVE = 0xE0
    PERIOD_S = 60.0 / 594
    CYCLE = [(0x04, 0x1000, 18), (0x04, 0x1100, 26), (0x04, 0x1000, 18), (0x10, 0x151C, 0x55AA)]

    def __init__(self, uc, base, display_backend, now, baud):
        super().__init__(None, display_backend, uc, ctx_addr=0, slave_addr=self.SLAVE, uart_mode=False)
        self.base = base
        self.now = now          # () -> guest seconds
        self.baud = baud        # () -> the firmware's baud rate on `base`, or None
        self._next = now()
        self._rx = bytearray()
        self._req = None        # (fc, reg) awaiting a reply
        self._i = 0
        self.stats = {"requests": 0, "replies": 0, "exceptions": 0, "no_reply": 0,
                      "bad": 0, "dropped": 0, "bytes": 0}
        self._stats_at = self._next
        self._stats_last = dict(self.stats)

    def _frame(self, fc, reg, arg):
        if fc == 0x10:  # write one register
            pdu = struct.pack('>BBHHBH', self.SLAVE, fc, reg, 1, 2, arg)
        else:
            pdu = struct.pack('>BBHH', self.SLAVE, fc, reg, arg)
        return pdu + struct.pack('<H', modbus_crc16(pdu))

    def _take_reply(self):
        buf = bytes(self._rx)
        if len(buf) < 5:
            return None
        if buf[1] & 0x80 or buf[1] == 0x10:
            n = 5 if buf[1] & 0x80 else 8
        else:
            n = 3 + buf[2] + 2
        if len(buf) < n:
            return None
        frame = buf[:n]
        del self._rx[:n]
        if modbus_crc16(frame[:-2]) != struct.unpack_from('<H', frame, n - 2)[0] or frame[0] != self.SLAVE:
            self.stats["bad"] += 1
            return None
        return frame

    def poll(self):
        """Called every emulator batch."""
        data = self.uc.ctl_uart_tx_pop(self.base)
        if data:
            self._rx.extend(data)
        frame = self._take_reply()
        if frame is not None and self._req is not None:
            fc, reg = self._req
            self._req = None
            if frame[1] & 0x80:
                self.stats["exceptions"] += 1
            else:
                self.stats["replies"] += 1
                if fc == 0x04:
                    self._pending_reg = reg
                    self._handle_response(fc, frame[3:-2])
        now = self.now()
        if now < self._next:
            return
        self._next += self.PERIOD_S
        if self._req is not None:
            self.stats["no_reply"] += 1
            self._req = None
        fc, reg, arg = self.CYCLE[self._i % len(self.CYCLE)]
        self._i += 1
        b = self.baud()
        if b is None or abs(b / 19200 - 1) > 0.03:
            self.stats["dropped"] += 1
            return
        frame = self._frame(fc, reg, arg)
        self._rx.clear()
        self.uc.ctl_uart_rx_push(self.base, frame)
        self.uc.ctl_uart_set_idle(self.base)
        self._req = (fc, reg)
        self.stats["requests"] += 1
        self.stats["bytes"] += len(frame)
        if now - self._stats_at >= 60.0:
            d = {k: self.stats[k] - self._stats_last[k] for k in self.stats}
            log.info(f"display bus (USART2, 0xE0): 60 s: {d['requests']} requests, {d['replies']} replies, "
                     f"{d['exceptions']} exceptions, {d['no_reply']} unanswered, {d['bytes']} B sent")
            self._stats_at, self._stats_last = now, dict(self.stats)


class DefmtDecoder:
    """Decodes defmt-encoded RTT frames using defmt-print subprocess."""

    def __init__(self, elf_path):
        import subprocess
        import shutil
        self._proc = None
        self._buf = b''
        defmt_bin = shutil.which("defmt-print")
        if not defmt_bin or not elf_path:
            return
        try:
            self._proc = subprocess.Popen(
                [defmt_bin, "-e", elf_path],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            import os
            os.set_blocking(self._proc.stdout.fileno(), False)
        except Exception:
            self._proc = None

    def feed(self, data: bytes):
        """Feed raw defmt bytes and return any decoded lines available."""
        if not self._proc:
            return []
        if data:
            try:
                self._proc.stdin.write(data)
                self._proc.stdin.flush()
            except (BrokenPipeError, OSError):
                self._proc = None
                return []
        # Read whatever is available (non-blocking)
        import select
        lines = []
        try:
            while select.select([self._proc.stdout], [], [], 0)[0]:
                chunk = self._proc.stdout.read(4096)
                if not chunk:
                    break
                self._buf += chunk
        except (BlockingIOError, OSError):
            pass
        # Split complete lines from buffer
        while b'\n' in self._buf:
            line, self._buf = self._buf.split(b'\n', 1)
            text = line.decode('utf-8', errors='replace').rstrip()
            if text:
                lines.append(text)
        return lines

    def close(self):
        if self._proc:
            try:
                self._proc.stdin.close()
                self._proc.wait(timeout=1)
            except Exception:
                self._proc.kill()
            self._proc = None


class RTTReader:
    """Reads SEGGER RTT output from emulated RAM.

    defmt-rtt writes log frames to a circular buffer in RAM. The RTT control
    block starts with the magic "SEGGER RTT" and contains:
      id: [u8; 16] = "SEGGER RTT\\0..."
      max_up_channels: u32
      max_down_channels: u32
      up_channel: { name_ptr, buffer_ptr, size, write, read, flags }

    The emulator reads between read..write and advances read.
    Raw bytes are returned — defmt decoding requires the ELF symbol table.
    """

    MAGIC = b"SEGGER RTT\x00\x00\x00\x00\x00\x00"
    HEADER_SIZE = 24  # id(16) + max_up(4) + max_down(4)
    CHANNEL_SIZE = 24  # name(4) + buffer(4) + size(4) + write(4) + read(4) + flags(4)

    def __init__(self):
        self.control_block_addr = None
        self.buffer_addr = None
        self.buffer_size = 0
        self.read_offset_addr = None
        self.write_offset_addr = None

    def find_control_block(self, uc, ram_start=0x20000000, ram_size=0x10000):
        """Search RAM for the RTT control block magic string."""
        try:
            ram = bytes(uc.mem_read(ram_start, ram_size))
        except Exception:
            return False
        idx = ram.find(self.MAGIC)
        if idx < 0:
            return False
        cb = ram_start + idx
        self.control_block_addr = cb
        # Parse channel: starts at cb + HEADER_SIZE
        ch_base = cb + self.HEADER_SIZE
        ch = ram[idx + self.HEADER_SIZE: idx + self.HEADER_SIZE + self.CHANNEL_SIZE]
        if len(ch) < self.CHANNEL_SIZE:
            return False
        self.buffer_addr = struct.unpack_from('<I', ch, 4)[0]   # buffer ptr
        self.buffer_size = struct.unpack_from('<I', ch, 8)[0]   # size
        self.write_offset_addr = ch_base + 12                   # write field
        self.read_offset_addr = ch_base + 16                    # read field
        return self.buffer_size > 0 and self.buffer_addr >= ram_start

    def read(self, uc):
        """Read available data from the RTT up channel. Returns bytes."""
        if not self.control_block_addr:
            return b''
        try:
            write = struct.unpack('<I', bytes(uc.mem_read(self.write_offset_addr, 4)))[0]
            read = struct.unpack('<I', bytes(uc.mem_read(self.read_offset_addr, 4)))[0]
        except Exception:
            return b''
        if write == read:
            return b''  # No new data
        if write > self.buffer_size or read > self.buffer_size:
            # Not (or no longer) the block we found: the firmware changed
            # under us (an update through the bootloader) or RAM holds a
            # stale copy. Find it again next time.
            self.control_block_addr = 0
            return b''
        if write > read:
            # Simple case: contiguous data
            count = write - read
            data = bytes(uc.mem_read(self.buffer_addr + read, count))
        else:
            # Wraparound: read to end + start to write
            tail = bytes(uc.mem_read(self.buffer_addr + read, self.buffer_size - read))
            head = bytes(uc.mem_read(self.buffer_addr, write))
            data = tail + head
        # Advance read pointer
        try:
            uc.mem_write(self.read_offset_addr, struct.pack('<I', write))
        except Exception:
            pass
        return data


def _s16(val):
    """Convert unsigned 16-bit to signed."""
    return val - 65536 if val > 32767 else val


class PylonCANDecoder:
    """Decodes Pylon CAN Bus protocol frames into structured data.

    Pylon CAN V1.3 uses these standard CAN IDs:
      0x351: charge/discharge voltage and current limits
      0x355: SOC and SOH
      0x356: battery voltage, current, temperature
      0x359: alarm and warning flags
      0x35E: product info string
    """

    def __init__(self):
        self.decoded = {}

    def feed(self, can_id, data):
        """Decode a CAN frame and merge into accumulated state."""
        if can_id == 0x351 and len(data) >= 8:
            cvl, ccl, dcl, dvl = struct.unpack_from('<HhHH', data)
            self.decoded.update(
                cvl=cvl / 10.0,        # charge voltage limit (V)
                ccl=ccl / 10.0,        # charge current limit (A)
                dcl=dcl / 10.0,        # discharge current limit (A)
                dvl=dvl / 10.0,        # discharge voltage limit (V)
            )
        elif can_id == 0x355 and len(data) >= 4:
            soc, soh = struct.unpack_from('<HH', data)
            self.decoded.update(soc=soc, soh=soh)
        elif can_id == 0x356 and len(data) >= 6:
            voltage, current, temp = struct.unpack_from('<hhh', data)
            self.decoded.update(
                pack_v=voltage / 100.0,   # V
                pack_i=current / 10.0,    # A
                pack_t=temp / 10.0,       # °C
            )
        elif can_id == 0x359 and len(data) >= 4:
            prot = struct.unpack_from('<H', data, 0)[0]
            alarm = struct.unpack_from('<H', data, 2)[0]
            # Decode protection bits
            prot_flags = []
            if prot & 0x02: prot_flags.append('CELL_UV')
            if prot & 0x04: prot_flags.append('CELL_OV')
            if prot & 0x08: prot_flags.append('DCHG_UV')
            if prot & 0x10: prot_flags.append('CHG_OV')
            if prot & 0x20: prot_flags.append('DCHG_OC')
            if prot & 0x40: prot_flags.append('CHG_OC')
            if prot & 0x80: prot_flags.append('TEMP_HI')
            # Decode alarm bits
            alarm_flags = []
            if alarm & 0x01: alarm_flags.append('CELL_UV')
            if alarm & 0x02: alarm_flags.append('CELL_OV')
            if alarm & 0x04: alarm_flags.append('DCHG_UV')
            if alarm & 0x08: alarm_flags.append('CHG_OV')
            if alarm & 0x10: alarm_flags.append('DCHG_TEMP')
            if alarm & 0x20: alarm_flags.append('CHG_TEMP')
            self.decoded.update(
                protection=prot_flags,
                alarms=alarm_flags,
                protection_raw=prot,
                alarm_raw=alarm,
            )
        elif can_id == 0x35E and len(data) >= 1:
            self.decoded['product'] = bytes(data).rstrip(b'\x00').decode('ascii', errors='replace')
        return self.decoded


class UARTDisplayLink:
    """Connects a USART peripheral model to a display backend via Seplos V2.

    Monitors the USART TX buffer for complete frames, parses them,
    and pushes telemetry to the display backend. This is how the real
    external display module receives data from the BMS.
    """

    def __init__(self, usart, display_backend):
        """
        usart: USART peripheral model (has .tx_buf)
        display_backend: DisplayBackend to push telemetry to
        """
        self.usart = usart
        self.display = display_backend
        self.parser = SeplosV2Parser()
        self._last_drain = 0

    def poll(self):
        """Drain UART TX buffer, parse frames, update display."""
        if not self.usart.tx_buf:
            return

        # Drain the TX buffer
        data = bytes(self.usart.tx_buf)
        self.usart.tx_buf.clear()

        frames = self.parser.feed(data)
        for frame in frames:
            if frame['cmd'] == '46':  # Telemetry response
                telem = parse_seplos_telemetry(frame['data'])
                if telem:
                    self.display.update_telemetry(**telem)
                    log.debug(f"UART display: pack={telem['pack_v']:.2f}V "
                              f"SOC={telem['soc']:.1f}% "
                              f"cells={len(telem['cells'])}")


# ═══════════════════════════════════════════════════════════════════════════════
# Seplos ASCII LCD protocol (XZH-LCD / "Voltronic 485")
# ═══════════════════════════════════════════════════════════════════════════════

def _seplos_checksum(data: bytes) -> int:
    """Two's complement negated sum (16-bit)."""
    s = sum(data) & 0xFFFF
    return ((~s) + 1) & 0xFFFF


def _seplos_encode_length(data_len: int) -> bytes:
    """Encode 12-bit data length with nibble checksum → 4 ASCII hex chars."""
    n0 = data_len & 0x0F
    n1 = (data_len >> 4) & 0x0F
    n2 = (data_len >> 8) & 0x0F
    chk = (0x10 - (n0 + n1 + n2)) & 0x0F
    return bytes([
        _nibble_hex(chk), _nibble_hex(n2), _nibble_hex(n1), _nibble_hex(n0)
    ])


def _nibble_hex(n: int) -> int:
    """Convert 0-15 to ASCII hex char."""
    return (0x30 + n) if n < 10 else (0x41 + n - 10)


def _byte_hex(b: int) -> bytes:
    """Convert byte to 2 uppercase ASCII hex chars."""
    return bytes([_nibble_hex((b >> 4) & 0xF), _nibble_hex(b & 0xF)])


def _hex_byte(hi: int, lo: int) -> int:
    """Decode 2 ASCII hex chars to byte."""
    def _n(c):
        if 0x30 <= c <= 0x39: return c - 0x30
        if 0x41 <= c <= 0x46: return c - 0x41 + 10
        if 0x61 <= c <= 0x66: return c - 0x61 + 10
        return 0
    return (_n(hi) << 4) | _n(lo)


def seplos_lcd_build_request(addr: int, cid2: int) -> bytes:
    """Build a Seplos ASCII request frame for XZH-LCD protocol.

    Frame: ~20AACC4F00LLLL[data]CCCC\\r
    - AA = address (hex)
    - CC = CID1 always "46"
    - 4F = CID2 (command byte as hex pair)
    - LLLL = length field (0 data bytes)
    - CCCC = checksum
    """
    buf = bytearray()
    buf.append(0x7E)  # SOF '~'
    buf.extend(b'20')  # Version
    buf.extend(_byte_hex(addr))  # Address
    buf.extend(b'46')  # CID1
    buf.extend(_byte_hex(cid2))  # CID2
    buf.extend(b'00')  # Padding
    # Length field: firmware expects hex_data_len + 2
    # (the +2 accounts for the CID2 "00" padding counted in the frame body)
    buf.extend(_seplos_encode_length(2))  # 0 hex data + 2

    # Checksum over bytes 1..end
    chk = _seplos_checksum(buf[1:])
    buf.extend(b'%04X' % chk)

    buf.append(0x0D)  # EOF CR
    return bytes(buf)


def seplos_lcd_parse_response(data: bytes):
    """Parse a Seplos ASCII response frame.

    Returns dict with 'address', 'cid2', 'payload' (binary bytes) or None.
    """
    if len(data) < 18:
        return None
    if data[0] != 0x7E or data[-1] != 0x0D:
        return None

    addr = _hex_byte(data[3], data[4])
    cid2 = _hex_byte(data[7], data[8])

    # Decode length field
    len_chars = data[11:15]
    n0 = _hex_byte(0x30, len_chars[3])
    n1 = _hex_byte(0x30, len_chars[2])
    n2 = _hex_byte(0x30, len_chars[1])
    chk_n = _hex_byte(0x30, len_chars[0])
    if (chk_n + n2 + n1 + n0) & 0x0F != 0:
        return None
    hex_data_len = (n2 << 8) | (n1 << 4) | n0

    # Extract hex-encoded data
    hex_start = 15
    hex_end = hex_start + hex_data_len
    if hex_end + 5 > len(data):
        return None

    # Verify checksum
    computed = _seplos_checksum(data[1:hex_end])
    received = int(data[hex_end:hex_end + 4], 16)
    if computed != received:
        log.debug(f"LCD checksum mismatch: computed=0x{computed:04X} received=0x{received:04X}")
        return None

    # Decode hex pairs to binary payload
    payload = bytearray()
    for i in range(hex_start, hex_end, 2):
        payload.append(_hex_byte(data[i], data[i + 1]))

    return {'address': addr, 'cid2': cid2, 'payload': bytes(payload)}


def seplos_lcd_parse_telemetry(payload: bytes):
    """Parse command 'a' telemetry response (49 binary bytes).

    Returns dict compatible with DisplayBackend.update_telemetry().
    """
    if len(payload) < 49:
        return None

    pack_v = struct.unpack_from('>H', payload, 0)[0] / 100.0
    pack_i = _s16(struct.unpack_from('>H', payload, 2)[0]) / 100.0
    soc_pct = payload[4]
    remaining_wh = struct.unpack_from('>H', payload, 5)[0]
    full_cap_wh = struct.unpack_from('>H', payload, 7)[0]
    charge_state = payload[9]
    cycle_count = payload[10]

    max_cell_v = struct.unpack_from('>H', payload, 11)[0]
    max_cell_idx = struct.unpack_from('>H', payload, 13)[0]
    min_cell_v = struct.unpack_from('>H', payload, 15)[0]
    min_cell_idx = struct.unpack_from('>H', payload, 17)[0]

    charge_limit = struct.unpack_from('>H', payload, 19)[0]
    discharge_limit = struct.unpack_from('>H', payload, 21)[0]

    # Temperature sensors (4 pairs of index + value at offsets 23-38)
    temps = []
    for offset in [25, 29, 31, 35]:
        kt = struct.unpack_from('>H', payload, offset)[0]
        if kt > 0:
            temps.append((kt - 2731) / 10.0)

    return {
        'pack_v': pack_v,
        'pack_i': pack_i,
        'soc': float(soc_pct),
        'cells': [],  # Telemetry 'a' has min/max but not per-cell
        'temps': temps,
        'faults': (0, 0),
        'mosfet': charge_state,
        'flags': 0,
        # Extra fields for LCD panel
        'remaining_wh': remaining_wh,
        'full_cap_wh': full_cap_wh,
        'cycle_count': cycle_count,
        'max_cell_v': max_cell_v,
        'max_cell_idx': max_cell_idx,
        'min_cell_v': min_cell_v,
        'min_cell_idx': min_cell_idx,
        'charge_limit': charge_limit,
        'discharge_limit': discharge_limit,
    }


class SeplosLCDLink:
    """Emulates the XZH-LCD display panel by reading BMS state directly from RAM.

    The real XZH-LCD protocol (index 13) is a Seplos ASCII RS485 protocol on
    USART2 that's dispatched via the protocol descriptor table — mutually
    exclusive with CAN protocols (Pylon, Victron, etc.). Since the user wants
    LCD data alongside CAN, this class reads the same BMS runtime state that the
    firmware populates and formats it as LCD telemetry, without needing the
    firmware's protocol #13 handler active.
    """

    def __init__(self, display_backend, uc, runtime_addr, config_addr):
        """
        display_backend: DisplayBackend to push telemetry to
        uc: Unicorn engine instance (for reading RAM)
        runtime_addr: bms_runtime_state_t base address
        config_addr: bms_config_t base address
        """
        self.display = display_backend
        self.uc = uc
        self.runtime_addr = runtime_addr
        self.config_addr = config_addr
        self.tick_count = 0

    def poll(self):
        """Called every emulator tick. Reads BMS state every 500 ticks."""
        self.tick_count += 1
        if self.tick_count % 500 != 0:
            return

        uc = self.uc
        rt = self.runtime_addr
        cfg = self.config_addr

        # Read pack telemetry from bms_runtime_state_t
        pack_v = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x00, 2)))[0]
        pack_i = struct.unpack_from('<h', bytes(uc.mem_read(rt + 0x02, 2)))[0]
        soc = struct.unpack_from('<h', bytes(uc.mem_read(rt + 0x0A, 2)))[0]
        remaining_wh = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x04, 2)))[0]
        full_cap_wh = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x06, 2)))[0]
        cycle_count = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x08, 2)))[0]
        max_cell_v = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x0C, 2)))[0]
        min_cell_v = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x0E, 2)))[0]
        charge_limit = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x18, 2)))[0]
        discharge_limit = struct.unpack_from('<H', bytes(uc.mem_read(rt + 0x1A, 2)))[0]
        charge_state = bytes(uc.mem_read(rt + 0x60, 1))[0]

        # Read cell voltages to find min/max indices
        cells_raw = bytes(uc.mem_read(rt + 0x24, 16))  # 8 × u16
        cells = [struct.unpack_from('<H', cells_raw, i*2)[0] for i in range(8)]
        max_idx = max(range(len(cells)), key=lambda i: cells[i]) + 1 if cells else 0
        min_idx = min(range(len(cells)), key=lambda i: cells[i] if cells[i] > 0 else 99999) + 1 if cells else 0

        # Read temperatures (NTC sensors at +0xBE, 4 × i16)
        temps_raw = bytes(uc.mem_read(rt + 0xBE, 8))
        temps = []
        for i in range(4):
            t = struct.unpack_from('<h', temps_raw, i*2)[0]
            if t > -400:
                temps.append((t - 2731) / 10.0 if t > 2000 else t / 10.0)

        # Config: OVP/UVP thresholds
        ovp = struct.unpack_from('<H', bytes(uc.mem_read(cfg + 0x1A, 2)))[0]
        uvp = struct.unpack_from('<H', bytes(uc.mem_read(cfg + 0x14, 2)))[0]
        ncells = struct.unpack_from('<H', bytes(uc.mem_read(cfg + 0x00, 2)))[0]

        telem = {
            'pack_v': pack_v / 100.0,
            'pack_i': pack_i / 100.0,
            'soc': soc / 10.0,
            'remaining_wh': remaining_wh,
            'full_cap_wh': full_cap_wh,
            'cycle_count': cycle_count,
            'max_cell_v': max_cell_v,
            'max_cell_idx': max_idx,
            'min_cell_v': min_cell_v,
            'min_cell_idx': min_idx,
            'charge_limit': charge_limit,
            'discharge_limit': discharge_limit,
            'charge_state': charge_state,
        }

        if hasattr(self.display, 'lcd_data'):
            self.display.lcd_data = telem
        if hasattr(self.display, 'lcd_config'):
            self.display.lcd_config = {
                'ovp_mv': ovp, 'uvp_mv': uvp, 'cell_count': ncells,
            }

    def _handle_response(self, cmd, payload):
        """Parse response and update display."""
        if cmd == 0x61:  # Telemetry
            telem = seplos_lcd_parse_telemetry(payload)
            if telem:
                self.lcd_data = telem
                # Update pack-level telemetry on the display
                self.display.update_telemetry(
                    pack_v=telem['pack_v'],
                    pack_i=telem['pack_i'],
                    soc=telem['soc'],
                    cells=telem['cells'],
                    temps=telem['temps'],
                    faults=telem['faults'],
                    mosfet=telem['mosfet'],
                    flags=telem['flags'],
                )
                # Store LCD-specific data for TUI panel
                if hasattr(self.display, 'lcd_data'):
                    self.display.lcd_data = telem
                log.debug(f"LCD telemetry: {telem['pack_v']:.2f}V "
                          f"{telem['pack_i']:.2f}A SOC={telem['soc']:.0f}%")
        elif cmd == 0x63:  # Config
            if len(payload) >= 9:
                ovp = struct.unpack_from('>H', payload, 0)[0]
                ovp_rel = struct.unpack_from('>H', payload, 2)[0]
                uvp = struct.unpack_from('>H', payload, 4)[0]
                uvp_rel = struct.unpack_from('>H', payload, 6)[0]
                ncells = payload[8]
                cfg = {'ovp_mv': ovp, 'ovp_release_mv': ovp_rel,
                       'uvp_mv': uvp, 'uvp_release_mv': uvp_rel,
                       'cell_count': ncells}
                if hasattr(self.display, 'lcd_config'):
                    self.display.lcd_config = cfg
                log.debug(f"LCD config: {ncells}S OVP={ovp}mV UVP={uvp}mV")
        elif cmd == 0x4F:  # Ping
            log.debug("LCD ping OK")
