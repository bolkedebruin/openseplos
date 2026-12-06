"""
LCD (master) client that drives UART5 in the emulator.

Mirrors the real Seplos LCD: sends Seplos V2 ASCII requests at ~1 Hz,
parses responses, and updates the display backend.

Wire model:
  - We push request bytes into `uart5.rx_buf` (what the BMS receives).
  - For each queued byte we pend the UART5 NVIC IRQ (53 on STM32F103VC)
    so the C firmware's `lcd_uart5_irq_handler` (0x08014ec0) fires — it
    reads ONE byte per invocation via RXNE, so we drip-feed one byte per
    main-loop tick while RXNEIE is enabled.
  - We read response bytes from `uart5.tx_buf` and feed a FrameScanner.
  - When a complete '~..CR' frame arrives we decode it with lcd_protocol.

Baud is 19200 per the LCD profile table, but the Python USART model
ignores BRR — the rate only affects documentation and TUI display.
"""

from __future__ import annotations
import logging
from typing import Optional, Callable

from lcd_protocol import (
    CMD_PING, CMD_TELEMETRY, CMD_VERSION, CMD_CONFIG, CMD_NAMES,
    DEFAULT_BMS_ADDR, FrameScanner, FrameError,
    build_request, parse_frame, decode_payload,
)

log = logging.getLogger(__name__)

# STM32F103VC NVIC IRQ for UART5 + canonical exception number.
UART5_IRQn = 53
UART5_EXC = 16 + UART5_IRQn  # 69
UART5_BASE = 0x40005000


class LcdClient:
    """LCD master over UART5 (Seplos V2 ASCII, 19200 baud).

    Talks to the C UART model in the Unicorn fork via ctl_uart_*:
      - ctl_uart_rx_push(UART5_BASE, bytes)  — inject request bytes into RX FIFO
      - ctl_uart_set_idle(UART5_BASE)        — raise IDLE flag (pends IRQ if IDLEIE)
      - ctl_uart_tx_pop(UART5_BASE)          — collect firmware's response bytes

    Per-byte ISR re-pending (RXNE level-sensitivity) is handled inside the
    fork's stm32_uart.c uart_update_irq() — no Python-side kicking needed.
    """

    # Request cycle — matches typical LCD polling order
    CYCLE = [CMD_PING, CMD_TELEMETRY, CMD_VERSION, CMD_CONFIG]

    def __init__(
        self,
        uc,                         # unicorn engine (for ctl_uart_*)
        display,                    # DisplayBackend
        bms_addr: int = DEFAULT_BMS_ADDR,
        uart_base: int = UART5_BASE,
        request_interval_ticks: int = 200,  # main loop runs ~100 Hz → 200 ticks ≈ 2 s
        response_timeout_ticks: int = 400,
    ):
        self.uc = uc
        self.uart_base = uart_base
        self.display = display
        self.bms_addr = bms_addr
        self.request_interval = request_interval_ticks
        self.response_timeout = response_timeout_ticks

        self._scanner = FrameScanner()
        self._cycle_idx = 0
        self._pending_cmd: Optional[int] = None
        self._last_request_tick = 0
        self._request_tick = 0
        self._tick = 0

        self.last_status = 'init'
        self.stats = {
            'requests': 0,
            'responses': 0,
            'errors': 0,
            'timeouts': 0,
        }

    # ------------------------------------------------------------------
    # Public state push — called from main loop
    # ------------------------------------------------------------------

    def poll(self):
        """One main-loop tick.  Drive TX/RX, feed display."""
        self._tick += 1
        import os
        if os.environ.get('TRACE_LCD') and self._tick % 100 == 0:
            log.info(f"[lcd tick={self._tick}] pending={self._pending_cmd} req_tick={self._request_tick}")

        # 1. Harvest any bytes the firmware has written to UART5 TX FIFO.
        try:
            tx = self.uc.ctl_uart_tx_pop(self.uart_base)
        except Exception:
            tx = b''
        if tx:
            if os.environ.get('TRACE_LCD'):
                log.info(f"[lcd tick={self._tick}] firmware wrote {len(tx)} byte(s): {tx.hex()[:40]}")
            for frame in self._scanner.feed(tx):
                self._handle_response(frame)

        # 2. Start a new request if the wire is idle and it's time.
        if self._pending_cmd is None:
            due = (self._tick - self._last_request_tick) >= self.request_interval
            if due:
                self._start_next_request()

        # 3. Timeout: if we're waiting too long for a response, drop and move on.
        if self._pending_cmd is not None:
            waited = self._tick - self._request_tick
            if waited > self.response_timeout:
                self.stats['timeouts'] += 1
                self.last_status = f'timeout on {CMD_NAMES[self._pending_cmd]}'
                log.info("LCD: timeout waiting for 0x%02X response",
                         self._pending_cmd)
                self._pending_cmd = None
                self._scanner.buf.clear()
                self._advance_cycle()
                self._push_display()

    # ------------------------------------------------------------------
    # Internal: request building / response decoding
    # ------------------------------------------------------------------

    def _start_next_request(self):
        cmd = self.CYCLE[self._cycle_idx]
        frame = build_request(self.bms_addr, cmd)
        self._pending_cmd = cmd
        self._request_tick = self._tick
        self._last_request_tick = self._tick
        self.stats['requests'] += 1
        self.last_status = f'tx {CMD_NAMES[cmd]}'
        self.display.seplos_lcd_last_tx = bytes(frame)
        self.display.seplos_lcd_last_cmd = cmd
        self._push_display()

        # Push the entire request into the C UART model's RX FIFO in one
        # shot, then raise the IDLE flag.  uart_update_irq inside the C
        # model pends UART5 IRQ if RXNEIE is enabled (so the firmware ISR
        # drains byte-by-byte) AND if IDLEIE is enabled (so embassy's
        # waker-on-IDLE wakes the task once the FIFO has been drained).
        try:
            self.uc.ctl_uart_rx_push(self.uart_base, frame)
            self.uc.ctl_uart_set_idle(self.uart_base)
        except Exception as e:
            log.warning("LCD: rx_push/set_idle failed: %s", e)
        log.info("LCD: tx %s (%d bytes pushed to UART5 RX FIFO)",
                 CMD_NAMES[cmd], len(frame))

    def _handle_response(self, raw: bytes):
        self.display.seplos_lcd_last_rx = raw
        try:
            frame = parse_frame(raw)
        except FrameError as e:
            self.stats['errors'] += 1
            self.last_status = f'parse error: {e}'
            log.debug("LCD: parse error: %s  raw=%s", e, raw.hex())
            self._push_display()
            return

        if self._pending_cmd is None:
            # Unexpected frame (firmware push, or stale reply). Ignore.
            self.last_status = 'unexpected frame'
            self._push_display()
            return

        if not frame.is_success_response:
            self.stats['errors'] += 1
            self.last_status = f'error 0x{frame.cid2:02X}'
            log.debug("LCD: firmware replied with error cid2=0x%02X", frame.cid2)
            self._pending_cmd = None
            self._advance_cycle()
            self._push_display()
            return

        # Successful response — decode against the pending command.
        try:
            decoded = decode_payload(self._pending_cmd, frame.payload)
        except FrameError as e:
            self.stats['errors'] += 1
            self.last_status = f'decode error: {e}'
            self._pending_cmd = None
            self._advance_cycle()
            self._push_display()
            return

        self.stats['responses'] += 1
        cmd_name = CMD_NAMES[self._pending_cmd]
        self.last_status = f'rx {cmd_name} ok'

        if self._pending_cmd == CMD_TELEMETRY:
            self.display.seplos_lcd_telemetry = decoded
        elif self._pending_cmd == CMD_VERSION:
            self.display.seplos_lcd_version = decoded
        elif self._pending_cmd == CMD_CONFIG:
            self.display.seplos_lcd_config = decoded

        self._pending_cmd = None
        self._advance_cycle()
        self._push_display()

    def _advance_cycle(self):
        self._cycle_idx = (self._cycle_idx + 1) % len(self.CYCLE)

    # ------------------------------------------------------------------
    # Display snapshot
    # ------------------------------------------------------------------

    def _push_display(self):
        self.display.seplos_lcd_status = self.last_status
        self.display.seplos_lcd_stats = dict(self.stats)

    # ------------------------------------------------------------------
    # Unicorn hooks
    # ------------------------------------------------------------------
    # Nothing here — the C UART model owns IRQ pending now.
