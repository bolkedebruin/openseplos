"""
The BLE module of the Seplos BMS 3.0 board on USART3 (PD8 TX / PD9 RX,
115200), with the Seplos app on the other side of the link.

The module is an HLK-B40 (Hi-Link) or a rebrand of it: the same AT set,
"XZH_B40_" for its "HLK_B40_" name, 115200 baud. Its lines on the board
(HLK-B40 user manual, table 2 and 4.2; the firmware's use matches):
  - PB12 -> RESET, active high (10k pull-down on the module side);
  - PC6  -> the function key, active low (pulled up); a press of 0.5-3 s
    switches the module from transparent mode, where it starts, to AT
    command mode; 8-20 s restores the factory settings;
  - PD14 -> the sleep input: high = hibernate, when SLEEPEN=1;
  - PB13 / PD15 <- probably two of its status outputs (not modelled: the
    firmware never reads them).

What the firmware does with it (C V1.43l 0x080093AC / helper 0x080095D8;
OpenSeplos src/comms/ble.rs): PB12 high 400 ms (reset), 2 s, PC6 low 1 s
(key: AT mode), then five settings, each as query, compare, set:
SLEEPEN=1, RFPOWER=16, NAME=<22 characters>, ROLE=1, ADVEN=1; then
AT+REBOOT=1 (back to transparent mode), and from then on USART3 is a
Modbus RTU slave at the pack address (rt+0x70).

This model:
  - starts in transparent mode, like the module: bytes from the MCU go to
    the app when one is connected and are dropped otherwise, so AT
    commands sent without a key press get no answer;
  - PB12 high holds it in reset (link dropped, nothing answered); when
    released it restarts in transparent mode, settings kept;
  - a key press (PC6 low, then high) enters AT mode and keeps the link;
    the press length is not checked: the emulator has no firmware clock at
    this level (WFE fast-forwards the timers inside the Unicorn fork, not
    vcycles), so the 0.5-3 s window and the 8-20 s factory reset are not
    modelled;
  - in AT mode it answers a query with its current setting ("AT+ROLE=0"),
    a set with "OK", AT+TS=1 with "OK" and back to transparent mode,
    AT+REBOOT=1 with its echo and a restart;
  - its settings are non-volatile, as in the module's own flash: kept in a
    JSON state file (state_path; seplos_emu puts it next to the EEPROM
    file, <eeprom>.ble.json), saved on every set, so they survive resets
    and later runs of the same board. Without a state file it starts as a
    module the firmware has already configured on this board
    (configured_settings(): the five settings and the name the firmware
    gives it), as on a pack that has booted before; then the firmware
    finds every setting right and sends no set commands. fresh=True starts
    it as from the factory (FACTORY_SETTINGS): the firmware then sets all
    five, with its 500 ms pause after each;
  - with quirks=True also one missed reply (the first RFPOWER query), one
    "AT+NAME=PARA ERR" and one refused set ("ERROR" to the first ROLE=1),
    to take the firmware through its retry paths;
  - after a restart with ADVEN=1 (advertising) the app connects and polls:
    FC04 0x1000 (telemetry) and 0x1100 (cells) at the pack address, one
    request every request_interval_ticks, checks each reply's CRC and
    keeps counts;
  - PD14 high with SLEEPEN=1: asleep, the serial port ignored.
A pin counts only while the MCU drives it (output mode); before the
firmware configures it, the module's own pull level applies.

Wire: the fork's C UART model at USART3 (ctl_uart_*, IRQ 39 -> exc 55).
Pushing bytes into RX is followed by IDLE, as a real line goes idle after
a frame: embassy's BufferedUart wakes a waiting read on IDLE.
"""

from __future__ import annotations

import json
import logging
import os
import struct

log = logging.getLogger(__name__)

USART3_BASE = 0x40004800
USART3_IRQn = 39
USART3_EXC = 16 + USART3_IRQn  # 55

# A module fresh from the factory.
FACTORY_SETTINGS = {
    "VER": "V1.0",
    "SLEEPEN": "0",
    "RFPOWER": "4",
    "NAME": "XZH_B40",
    "ROLE": "0",
    "ADVEN": "0",
    "TS": "0",
}

UID_ADDR = 0x1FFFF7E8          # the MCU unique ID (96 bits)
SERIAL_ADDR = 0x0803F000 + 0x52  # the serial number after its 2-digit prefix (secondary page)


def board_name(serial: bytes, uid0: int, uid1: int) -> str:
    """The 22 characters the firmware sends with AT+NAME= (C 0x0800991C,
    OpenSeplos src/comms/ble.rs build_name): "XZH_B40_" and 14 hex digits
    of the unique ID, lowest nibble first, when the serial starts with
    "000"; else the serial up to the first space/NUL/CR/LF, padded with
    spaces."""
    def s(i):
        return serial[i] if i < len(serial) else 0
    if serial[:3] == b"000":
        hexd = "0123456789ABCDEF"
        return ("XZH_B40_" + "".join(hexd[(uid0 >> 4 * k) & 0xF] for k in range(8))
                + "".join(hexd[(uid1 >> 4 * k) & 0xF] for k in range(6)))
    n = next((i for i in range(0x1E) if s(i) in (0x20, 0, 0x0D, 0x0A)), 0x1E)
    if n == 0:
        return "XZH_B40_" + "\0" * 14
    return "".join(chr(s(i)) if i < n else " " for i in range(22))


def configured_settings(uc) -> dict:
    """The settings of a module the firmware has configured on this board:
    SLEEPEN=1, RFPOWER=16, ROLE=1, ADVEN=1 and the name from the emulated
    serial number and unique ID (read from the emulator's memory)."""
    uid0, uid1 = struct.unpack("<II", bytes(uc.mem_read(UID_ADDR, 8)))
    name = board_name(bytes(uc.mem_read(SERIAL_ADDR, 0x1E)), uid0, uid1)
    return dict(FACTORY_SETTINGS, SLEEPEN="1", RFPOWER="16", NAME=name, ROLE="1", ADVEN="1")


# What the app reads: (register, count).
APP_REQUESTS = [(0x1000, 0x12), (0x1100, 0x1A)]

# The MCU pins wired to the module: (port, pin, level while not driven).
RESET_PIN = ("B", 12, 0)   # module RESET, 10k pull-down
KEY_PIN = ("C", 6, 1)      # function key, pulled up
SLEEP_PIN = ("D", 14, 1)   # sleep input, high when floating

# Ticks from a restart until the app has connected (advertising, scan,
# connect); short against the app's request interval.
CONNECT_TICKS = 50


def modbus_crc(data: bytes) -> bytes:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return struct.pack("<H", crc)


class BleModule:
    """The HLK-B40-type module on USART3 and the app behind it."""

    def __init__(
        self,
        uc,
        gpio,                               # SeplosEmulator.gpio
        pack_address,                       # callable: the firmware's rt+0x70
        uart_base: int = USART3_BASE,
        quirks: bool = False,
        request_interval_ticks: int = 200,  # as lcd_client.py
        response_timeout_ticks: int = 400,
        state_path: str | None = None,      # the module's flash (JSON)
        fresh: bool = False,                # start as from the factory
    ):
        self.uc = uc
        self.gpio = gpio
        self.pack_address = pack_address
        self.uart_base = uart_base
        self.state_path = state_path
        if fresh:
            self.settings = dict(FACTORY_SETTINGS)
            origin = "fresh from the factory"
        elif state_path and os.path.exists(state_path):
            with open(state_path) as f:
                self.settings = dict(FACTORY_SETTINGS, **json.load(f))
            origin = f"settings from {state_path}"
        else:
            # configured_settings() reads the serial number from the emulated
            # flash, which seplos_emu programs after this: at the first poll.
            self.settings = None
        if self.settings is not None:
            self._settings_ready(origin)
        self.quirks = {"RFPOWER?": 1, "NAME?": 1, "ROLE=": 1} if quirks else {}
        self.request_interval = request_interval_ticks
        self.response_timeout = response_timeout_ticks

        self.mode = "transparent"       # "transparent" or "at"
        self.in_reset = False
        self.connected = False          # the app's BLE link
        self._connect_at = None         # tick at which the app connects
        self._key_down = False
        self._line = bytearray()
        self._reply = bytearray()
        self._pending = None            # (register, count, tick sent)
        self._next = 0
        self._last_request_tick = 0
        self._tick = 0

        self.last_status = "transparent, not connected"
        self.stats = {"at_commands": 0, "dropped_bytes": 0, "requests": 0,
                      "responses": 0, "errors": 0, "timeouts": 0}

    # ------------------------------------------------------------------
    # The pins

    def _level(self, pin) -> int:
        """The level the module sees on a pin: the MCU's output while the
        pin is an output (CRL/CRH MODE != 0), else the module's pull."""
        port, n, idle = pin
        g = self.gpio[port]
        cr = g.regs[0x00 if n < 8 else 0x04]
        if (cr >> (4 * (n % 8))) & 0x3 == 0:
            return idle
        return (g.regs[0x0C] >> n) & 1

    def _watch_pins(self):
        reset = self._level(RESET_PIN) == 1
        if reset and not self.in_reset:
            self.in_reset = True
            self._drop_link("reset (PB12 high)")
        elif not reset and self.in_reset:
            self.in_reset = False
            self._restart("reset released")

        down = self._level(KEY_PIN) == 0
        if down and not self._key_down:
            self._key_down = True
        elif not down and self._key_down:
            self._key_down = False
            if not self.in_reset and self.mode == "transparent":
                self.mode = "at"
                self._line.clear()
                self.last_status = "AT mode"
                log.info("BLE: key pressed (PC6): AT command mode")

    def _asleep(self) -> bool:
        return self.settings.get("SLEEPEN") == "1" and self._level(SLEEP_PIN) == 1

    def _restart(self, why: str):
        """Module start: transparent mode, settings kept; with advertising
        on, the app connects shortly after."""
        self.mode = "transparent"
        self._line.clear()
        self._drop_link(None)
        if self.settings.get("ADVEN") == "1":
            self._connect_at = self._tick + CONNECT_TICKS
        self.last_status = f"transparent ({why})"
        log.info("BLE: restart (%s), transparent mode%s", why,
                 ", advertising as " + self.settings.get("NAME", "")
                 if self._connect_at is not None else "")

    def _drop_link(self, why):
        if self.connected:
            log.info("BLE: link down%s", f" ({why})" if why else "")
        self.connected = False
        self._connect_at = None
        self._pending = None
        self._reply.clear()

    # ------------------------------------------------------------------

    def poll(self):
        """One main-loop tick."""
        if self.settings is None:
            self.settings = configured_settings(self.uc)
            self._settings_ready("configured by the firmware before (no state file yet)")
        self._tick += 1
        self._watch_pins()
        try:
            tx = self.uc.ctl_uart_tx_pop(self.uart_base)
        except Exception:
            tx = b""
        if self.in_reset or self._asleep():
            if tx:
                self.stats["dropped_bytes"] += len(tx)
            return
        if tx:
            if self.mode == "at":
                self._at_bytes(tx)
            elif self.connected:
                self._reply.extend(tx)
            else:
                self.stats["dropped_bytes"] += len(tx)
                if self.stats["dropped_bytes"] == len(tx):
                    log.info("BLE: %d bytes in transparent mode with no app connected "
                             "(dropped): %r", len(tx), bytes(tx[:24]))
        if self._connect_at is not None and self._tick >= self._connect_at:
            self._connect_at = None
            self.connected = True
            self._last_request_tick = self._tick
            self._reply.clear()
            self.last_status = f"link up as {self.settings.get('NAME')}"
            log.info("BLE: link up (name %s)", self.settings.get("NAME"))
        if self.connected and self.mode == "transparent":
            self._app()

    def _push(self, data: bytes):
        self.uc.ctl_uart_rx_push(self.uart_base, data)
        self.uc.ctl_uart_set_idle(self.uart_base)

    # ------------------------------------------------------------------
    # AT mode

    def _at_bytes(self, data: bytes):
        self._line.extend(data)
        while b"\r\n" in self._line and self.mode == "at":
            end = self._line.index(b"\r\n") + 2
            line, self._line = bytes(self._line[:end]), self._line[end:]
            self._at_command(line)

    def _settings_ready(self, origin: str):
        log.info("BLE module: %s: %s", origin,
                 ", ".join(f"{k}={v!r}" for k, v in self.settings.items()))
        self._save()

    def _save(self):
        """Write the settings to the state file (the module's flash)."""
        if self.state_path:
            tmp = self.state_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(self.settings, f, indent=1, sort_keys=True)
            os.replace(tmp, self.state_path)

    def _at_command(self, line: bytes):
        s = line.decode(errors="replace").rstrip("\r\n")
        self.stats["at_commands"] += 1
        reply = None
        if s == "AT+REBOOT=1":
            reply = line
        elif s == "AT+TS=1":
            reply = b"OK\r\n"
        elif s.startswith("AT+") and s.endswith("=?"):
            key = s[3:-2]
            if self._quirk(key + "?"):
                reply = b"AT+NAME=PARA ERR\r\n" if key == "NAME" else None
            else:
                reply = f"AT+{key}={self.settings.get(key, '')}\r\n".encode()
        elif s.startswith("AT+") and "=" in s:
            key, value = s[3:].split("=", 1)
            if self._quirk(key + "="):
                reply = b"ERROR\r\n"
            else:
                self.settings[key] = value
                self._save()
                reply = b"OK\r\n"
        log.info("BLE: %r -> %r", s, reply.decode() if reply else None)
        if reply:
            self._push(reply)
        if s == "AT+REBOOT=1":
            self._restart("AT+REBOOT=1")
        elif s == "AT+TS=1":
            self.mode = "transparent"
            self.last_status = "transparent (AT+TS=1)"

    def _quirk(self, key: str) -> bool:
        if self.quirks.get(key):
            self.quirks[key] -= 1
            return True
        return False

    # ------------------------------------------------------------------
    # The app, once the link is up

    def _app(self):
        if self._pending is not None:
            reg, count, sent = self._pending
            want = 5 + 2 * count
            if len(self._reply) >= want or (len(self._reply) >= 5 and self._reply[1] & 0x80):
                self._answer(reg, bytes(self._reply))
            elif self._tick - sent > self.response_timeout:
                self.stats["timeouts"] += 1
                self.last_status = f"timeout on FC04 {reg:#06x}"
                log.info("BLE: timeout on FC04 %#06x (%d bytes)", reg, len(self._reply))
                self._pending = None
                self._reply.clear()
            return
        if self._tick - self._last_request_tick >= self.request_interval:
            reg, count = APP_REQUESTS[self._next]
            self._next = (self._next + 1) % len(APP_REQUESTS)
            frame = bytes([self.pack_address(), 0x04, reg >> 8, reg & 0xFF, count >> 8, count & 0xFF])
            frame += modbus_crc(frame)
            self._reply.clear()
            self._pending = (reg, count, self._tick)
            self._last_request_tick = self._tick
            self.stats["requests"] += 1
            self._push(frame)

    def _answer(self, reg: int, raw: bytes):
        self._pending = None
        self._reply.clear()
        if len(raw) < 5 or modbus_crc(raw[:-2]) != raw[-2:]:
            self.stats["errors"] += 1
            self.last_status = f"bad reply to FC04 {reg:#06x}"
            log.info("BLE: bad reply to FC04 %#06x: %s", reg, raw.hex())
            return
        if raw[1] & 0x80:
            self.stats["errors"] += 1
            self.last_status = f"exception {raw[2]} to FC04 {reg:#06x}"
        else:
            self.stats["responses"] += 1
            self.last_status = f"FC04 {reg:#06x}: {raw[2]} bytes"
        if self.stats["responses"] <= 2 or raw[1] & 0x80:
            log.info("BLE: FC04 %#06x -> %s", reg, raw.hex())
        if self.stats["requests"] % 50 == 0:
            log.info("BLE: %(requests)d requests, %(responses)d replies, %(errors)d bad, "
                     "%(timeouts)d timeouts, %(dropped_bytes)d bytes dropped", self.stats)
