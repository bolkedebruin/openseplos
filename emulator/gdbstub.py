"""
GDB Remote Serial Protocol stub for Unicorn Engine.

Allows Ghidra's debugger (or any GDB client) to connect to the
emulator for interactive debugging: breakpoints, stepping, register
and memory inspection.

Usage:
    stub = GDBStub(uc, port=1234)
    stub.start()  # starts listening thread
    # ... run emulation, checking stub.should_stop() between batches
    stub.wait_for_resume()  # blocks until GDB sends 'c' or 's'

Protocol: GDB Remote Serial Protocol over TCP.
Target: ARM Cortex-M3 (Thumb mode, 16 core regs + xPSR)
"""

import socket
import struct
import threading
import logging

from unicorn.arm_const import *

log = logging.getLogger("gdbstub")

# ARM register order for GDB (r0-r12, sp, lr, pc, xpsr, then FP regs)
ARM_REGS = [
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6, UC_ARM_REG_R7,
    UC_ARM_REG_R8, UC_ARM_REG_R9, UC_ARM_REG_R10, UC_ARM_REG_R11,
    UC_ARM_REG_R12, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
    UC_ARM_REG_XPSR,
]
NUM_REGS = 17  # r0-r12, sp, lr, pc, cpsr


class GDBStub:
    """GDB Remote Serial Protocol server for Unicorn ARM emulation."""

    def __init__(self, uc, port=1234):
        self.uc = uc
        self.port = port
        self.conn = None
        self.server = None
        self.connected = False
        self.breakpoints = set()      # addresses with SW breakpoints
        self._stop_reason = None      # 'breakpoint', 'step', 'interrupt'
        self._should_stop = False
        self._single_step = False
        self._resume_event = threading.Event()
        self._stopped_event = threading.Event()
        self._lock = threading.Lock()
        self._running = False

    def start(self):
        """Start the GDB server in a background thread."""
        self._running = True
        t = threading.Thread(target=self._server_loop, daemon=True)
        t.start()
        log.info(f"GDB stub listening on port {self.port}")
        log.info(f"Connect from Ghidra: target remote localhost:{self.port}")

    def stop(self):
        """Shut down the GDB server."""
        self._running = False
        if self.conn:
            try:
                self.conn.close()
            except OSError:
                pass
        if self.server:
            try:
                self.server.close()
            except OSError:
                pass

    def check_breakpoint(self, pc):
        """Called by the emulator after each batch. Returns True if we should stop."""
        if pc in self.breakpoints:
            self._stop_reason = 'breakpoint'
            return True
        if self._single_step:
            self._single_step = False
            self._stop_reason = 'step'
            return True
        if self._should_stop:
            self._should_stop = False
            self._stop_reason = 'interrupt'
            return True
        return False

    def notify_stopped(self):
        """Called by emulator when it has stopped (breakpoint/step/interrupt)."""
        self._stopped_event.set()
        if self.connected:
            self._send_stop_reply()

    def wait_for_resume(self):
        """Block until GDB sends continue or step."""
        self._resume_event.clear()
        self._resume_event.wait()

    def request_stop(self):
        """Request the emulator to stop (Ctrl+C from GDB)."""
        self._should_stop = True

    # --- GDB Protocol ---

    def _server_loop(self):
        """Accept connections and handle GDB protocol."""
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(('0.0.0.0', self.port))
        self.server.listen(1)
        self.server.settimeout(1.0)

        while self._running:
            try:
                conn, addr = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            log.info(f"GDB connected from {addr}")
            self.conn = conn
            self.connected = True
            self._should_stop = True  # Stop emulation on connect

            try:
                self._handle_connection()
            except (ConnectionResetError, BrokenPipeError, OSError):
                pass
            finally:
                self.connected = False
                self.conn = None
                log.info("GDB disconnected")
                self._resume_event.set()  # Unblock emulator

    def _handle_connection(self):
        """Process GDB packets from the connection."""
        buf = b''
        while self._running and self.connected:
            try:
                self.conn.settimeout(0.5)
                data = self.conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break

            if not data:
                break

            buf += data

            # Handle Ctrl+C (0x03)
            while b'\x03' in buf:
                idx = buf.index(b'\x03')
                buf = buf[:idx] + buf[idx+1:]
                self.request_stop()

            # Parse GDB packets: $data#checksum
            while b'$' in buf and b'#' in buf:
                start = buf.index(b'$')
                end = buf.index(b'#', start)
                if end + 2 > len(buf):
                    break  # Need more data for checksum
                pkt = buf[start+1:end].decode('ascii', errors='replace')
                buf = buf[end+3:]
                self._send_ack()
                self._handle_packet(pkt)

    def _handle_packet(self, pkt):
        """Process a single GDB packet."""
        if not pkt:
            return

        cmd = pkt[0]

        if cmd == '?':
            # Stop reason
            self._send_pkt('S05')  # SIGTRAP

        elif cmd == 'g':
            # Read all registers
            vals = []
            for reg in ARM_REGS:
                v = self.uc.reg_read(reg)
                vals.append(struct.pack('<I', v).hex())
            # Pad with zeros for FP registers GDB expects
            while len(vals) < 26:
                vals.append('00000000')
            self._send_pkt(''.join(vals))

        elif cmd == 'G':
            # Write all registers
            hex_data = pkt[1:]
            for i, reg in enumerate(ARM_REGS):
                off = i * 8
                if off + 8 <= len(hex_data):
                    val = struct.unpack('<I', bytes.fromhex(hex_data[off:off+8]))[0]
                    self.uc.reg_write(reg, val)
            self._send_pkt('OK')

        elif cmd == 'p':
            # Read single register
            reg_num = int(pkt[1:], 16)
            if reg_num < len(ARM_REGS):
                v = self.uc.reg_read(ARM_REGS[reg_num])
                self._send_pkt(struct.pack('<I', v).hex())
            elif reg_num == 25:  # CPSR/xPSR
                v = self.uc.reg_read(UC_ARM_REG_XPSR)
                self._send_pkt(struct.pack('<I', v).hex())
            else:
                self._send_pkt('00000000')

        elif cmd == 'P':
            # Write single register
            reg_str, val_str = pkt[1:].split('=')
            reg_num = int(reg_str, 16)
            val = struct.unpack('<I', bytes.fromhex(val_str[:8]))[0]
            if reg_num < len(ARM_REGS):
                self.uc.reg_write(ARM_REGS[reg_num], val)
            self._send_pkt('OK')

        elif cmd == 'm':
            # Read memory
            addr_str, length_str = pkt[1:].split(',')
            addr = int(addr_str, 16)
            length = int(length_str, 16)
            try:
                data = bytes(self.uc.mem_read(addr, length))
                self._send_pkt(data.hex())
            except Exception:
                self._send_pkt('E01')

        elif cmd == 'M':
            # Write memory
            header, hex_data = pkt[1:].split(':')
            addr_str, length_str = header.split(',')
            addr = int(addr_str, 16)
            data = bytes.fromhex(hex_data)
            try:
                self.uc.mem_write(addr, data)
                self._send_pkt('OK')
            except Exception:
                self._send_pkt('E01')

        elif cmd == 'X':
            # Write memory (binary)
            header, bin_data = pkt[1:].split(':', 1)
            addr_str, length_str = header.split(',')
            addr = int(addr_str, 16)
            length = int(length_str, 16)
            try:
                self.uc.mem_write(addr, bin_data[:length].encode('latin-1'))
                self._send_pkt('OK')
            except Exception:
                self._send_pkt('E01')

        elif cmd == 'c':
            # Continue
            if len(pkt) > 1:
                addr = int(pkt[1:], 16)
                self.uc.reg_write(UC_ARM_REG_PC, addr)
            self._single_step = False
            self._resume_event.set()

        elif cmd == 's':
            # Single step
            if len(pkt) > 1:
                addr = int(pkt[1:], 16)
                self.uc.reg_write(UC_ARM_REG_PC, addr)
            self._single_step = True
            self._resume_event.set()

        elif cmd == 'Z':
            # Set breakpoint: Z0,addr,kind
            parts = pkt[1:].split(',')
            bp_type = int(parts[0])
            addr = int(parts[1], 16)
            if bp_type == 0 or bp_type == 1:  # SW or HW breakpoint
                self.breakpoints.add(addr)
                log.info(f"Breakpoint set at 0x{addr:08X}")
            self._send_pkt('OK')

        elif cmd == 'z':
            # Remove breakpoint
            parts = pkt[1:].split(',')
            bp_type = int(parts[0])
            addr = int(parts[1], 16)
            self.breakpoints.discard(addr)
            self._send_pkt('OK')

        elif cmd == 'q':
            # Query packets
            if pkt.startswith('qSupported'):
                self._send_pkt('PacketSize=4000;swbreak+;hwbreak+')
            elif pkt.startswith('qAttached'):
                self._send_pkt('1')
            elif pkt.startswith('qC'):
                self._send_pkt('QC1')
            elif pkt.startswith('qfThreadInfo'):
                self._send_pkt('m1')
            elif pkt.startswith('qsThreadInfo'):
                self._send_pkt('l')
            elif pkt.startswith('qTStatus'):
                self._send_pkt('')
            elif pkt.startswith('qOffsets'):
                self._send_pkt('Text=0;Data=0;Bss=0')
            else:
                self._send_pkt('')

        elif cmd == 'H':
            # Set thread
            self._send_pkt('OK')

        elif cmd == 'D':
            # Detach
            self._send_pkt('OK')
            self.connected = False
            self._resume_event.set()

        elif cmd == 'k':
            # Kill
            self.connected = False
            self._resume_event.set()

        elif cmd == 'v':
            if pkt.startswith('vCont?'):
                self._send_pkt('vCont;c;s')
            elif pkt.startswith('vCont;c'):
                self._single_step = False
                self._resume_event.set()
            elif pkt.startswith('vCont;s'):
                self._single_step = True
                self._resume_event.set()
            else:
                self._send_pkt('')

        else:
            self._send_pkt('')

    def _send_stop_reply(self):
        """Send a stop reply to GDB (T05 = SIGTRAP)."""
        pc = self.uc.reg_read(UC_ARM_REG_PC)
        # T05 with PC register (reg 15)
        pc_hex = struct.pack('<I', pc).hex()
        self._send_pkt(f'T05thread:01;0f:{pc_hex};')

    def _send_pkt(self, data):
        """Send a GDB packet."""
        if not self.conn:
            return
        cksum = sum(data.encode('ascii')) & 0xFF
        pkt = f'${data}#{cksum:02x}'
        try:
            self.conn.sendall(pkt.encode('ascii'))
        except OSError:
            pass

    def _send_ack(self):
        """Send ACK."""
        if self.conn:
            try:
                self.conn.sendall(b'+')
            except OSError:
                pass
