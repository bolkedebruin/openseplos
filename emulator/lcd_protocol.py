"""
Seplos V2 ASCII LCD protocol (UART5 / RS485, 19200 baud).

Mirrors attic/xzh_lcd.rs.  Used by the emulator to drive
the LCD side of the wire: the LCD is the master, the BMS is the slave at
address 0x12.  Commands (CID2):

    'O' (0x4F): ping         -- empty response
    'a' (0x61): telemetry    -- 49 binary bytes
    'b' (0x62): fw version   -- 4 binary bytes
    'c' (0x63): config       -- 9 binary bytes

Frame format:

    ~ 2 0 AA CC DD 0 0 LLLL <hex data> CCCC \r
    0 1 2 3 4 5 6 7 8 9 10 11..14 15..         ..  N

    SOF  : 0x7E  ('~')
    VV   : "20"  (version)
    AA   : device address as 2 hex chars (0x12 -> "12")
    CC   : CID1 = "46"  ('F' = 0x46)
    DD   : CID2 = command byte in request, "00" in response
    LLLL : 4-char nibble-checksummed 12-bit data length
    data : binary payload hex-encoded (uppercase) — 2 chars per byte
    CCCC : 16-bit negated sum of bytes 1..<data_end>, big-endian hex
    EOF  : 0x0D  ('\r')
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Optional

# ---------------------------------------------------------------------------
# Frame constants
# ---------------------------------------------------------------------------

SOF = 0x7E  # '~'
EOF = 0x0D  # '\r'
CID1 = 0x46  # 'F'

CMD_PING = ord('O')
CMD_TELEMETRY = ord('a')
CMD_VERSION = ord('b')
CMD_CONFIG = ord('c')

CMD_NAMES = {
    CMD_PING: 'PING',
    CMD_TELEMETRY: 'TELEMETRY',
    CMD_VERSION: 'VERSION',
    CMD_CONFIG: 'CONFIG',
}

DEFAULT_BMS_ADDR = 0x12

# Max RX frame the firmware accepts (firmware limit: 0x9F)
MAX_RX_FRAME = 160
# Max TX frame we'd ever build (49 binary payload = 98 hex + 20 framing)
MAX_TX_FRAME = 128

# ---------------------------------------------------------------------------
# Hex / checksum helpers (pure Python, direct port from xzh_lcd.rs)
# ---------------------------------------------------------------------------

def nibble_to_hex(n: int) -> int:
    n &= 0x0F
    return (ord('0') + n) if n < 10 else (ord('A') + n - 10)


def hex_to_nibble(c: int) -> int:
    if ord('0') <= c <= ord('9'):
        return c - ord('0')
    if ord('A') <= c <= ord('F'):
        return c - ord('A') + 10
    if ord('a') <= c <= ord('f'):
        return c - ord('a') + 10
    return 0


def byte_to_hex(b: int) -> bytes:
    return bytes([nibble_to_hex(b >> 4), nibble_to_hex(b & 0x0F)])


def hex_to_byte(hi: int, lo: int) -> int:
    return (hex_to_nibble(hi) << 4) | hex_to_nibble(lo)


def checksum(data: bytes) -> int:
    """Seplos frame checksum: two's-complement of the 16-bit sum of bytes."""
    s = 0
    for b in data:
        s = (s + b) & 0xFFFF
    return ((~s) + 1) & 0xFFFF


def encode_length(data_len: int) -> bytes:
    """Encode the 4-char LENGTH field (top nibble = nibble-sum checksum)."""
    n0 = data_len & 0x0F
    n1 = (data_len >> 4) & 0x0F
    n2 = (data_len >> 8) & 0x0F
    chk = (0x10 - ((n0 + n1 + n2) & 0x0F)) & 0x0F
    return bytes([
        nibble_to_hex(chk),
        nibble_to_hex(n2),
        nibble_to_hex(n1),
        nibble_to_hex(n0),
    ])


def decode_length(chars: bytes) -> Optional[int]:
    """Decode + validate the LENGTH field. Returns data_len or None on bad checksum."""
    if len(chars) != 4:
        return None
    chk = hex_to_nibble(chars[0])
    n2 = hex_to_nibble(chars[1])
    n1 = hex_to_nibble(chars[2])
    n0 = hex_to_nibble(chars[3])
    if ((chk + n2 + n1 + n0) & 0x0F) != 0:
        return None
    return (n2 << 8) | (n1 << 4) | n0


# ---------------------------------------------------------------------------
# Parsed frame
# ---------------------------------------------------------------------------

@dataclass
class Frame:
    """A decoded Seplos V2 frame (request or response)."""
    address: int
    cid2: int  # request: command letter; response: 0x00 on success
    payload: bytes

    @property
    def is_success_response(self) -> bool:
        return self.cid2 == 0x00


class FrameError(Exception):
    pass


# ---------------------------------------------------------------------------
# Frame builder (we're the LCD master — this builds requests)
# ---------------------------------------------------------------------------

def build_frame(address: int, cid2: int, payload: bytes = b'') -> bytes:
    """Build a Seplos V2 ASCII frame.  For LCD-side use, payload is empty
    (all four LCD commands are read-only with no body)."""
    hex_data_len = 2 * len(payload)
    out = bytearray()
    out.append(SOF)
    out += b'20'
    out += byte_to_hex(address)
    out += byte_to_hex(CID1)
    out += byte_to_hex(cid2)
    out += b'00'  # padding
    out += encode_length(hex_data_len)
    for b in payload:
        out += byte_to_hex(b)
    # Checksum over bytes 1..end_of_hex_data
    chk = checksum(bytes(out[1:]))
    out.append(nibble_to_hex(chk >> 12))
    out.append(nibble_to_hex(chk >> 8))
    out.append(nibble_to_hex(chk >> 4))
    out.append(nibble_to_hex(chk))
    out.append(EOF)
    return bytes(out)


def build_request(address: int, command: int) -> bytes:
    """Shorthand: build an LCD request (empty payload)."""
    return build_frame(address, command)


# ---------------------------------------------------------------------------
# Frame parser
# ---------------------------------------------------------------------------

def parse_frame(buf: bytes, expected_addr: Optional[int] = None) -> Frame:
    """Parse a Seplos V2 ASCII frame.  Raises FrameError on any problem."""
    # SOF + 14-char header + 4-char checksum + EOF = 20 bytes minimum
    if len(buf) < 20:
        raise FrameError(f"frame too short: {len(buf)} bytes")
    if buf[0] != SOF:
        raise FrameError(f"bad SOF: 0x{buf[0]:02X}")
    if buf[-1] != EOF:
        raise FrameError(f"bad EOF: 0x{buf[-1]:02X}")

    addr = hex_to_byte(buf[3], buf[4])
    if expected_addr is not None and addr != expected_addr:
        raise FrameError(f"address mismatch: got 0x{addr:02X}, want 0x{expected_addr:02X}")

    cid1 = hex_to_byte(buf[5], buf[6])
    if cid1 != CID1:
        raise FrameError(f"bad CID1: 0x{cid1:02X}")

    cid2 = hex_to_byte(buf[7], buf[8])

    data_len = decode_length(bytes(buf[11:15]))
    if data_len is None:
        raise FrameError("bad length-field checksum")

    expected_len = 15 + data_len + 4 + 1
    if len(buf) < expected_len:
        raise FrameError(f"declared length {data_len} exceeds buffer ({len(buf)} bytes)")

    chk_start = 15 + data_len
    computed = checksum(bytes(buf[1:chk_start]))
    received = (
        (hex_to_nibble(buf[chk_start]) << 12)
        | (hex_to_nibble(buf[chk_start + 1]) << 8)
        | (hex_to_nibble(buf[chk_start + 2]) << 4)
        | hex_to_nibble(buf[chk_start + 3])
    )
    if computed != received:
        raise FrameError(f"bad frame checksum: got 0x{received:04X}, want 0x{computed:04X}")

    # Decode hex-encoded payload
    hex_payload = buf[15:chk_start]
    if len(hex_payload) % 2 != 0:
        raise FrameError("odd hex-data length")
    payload = bytes(
        hex_to_byte(hex_payload[i], hex_payload[i + 1])
        for i in range(0, len(hex_payload), 2)
    )
    return Frame(address=addr, cid2=cid2, payload=payload)


# ---------------------------------------------------------------------------
# Payload decoders (for the responses the BMS sends back)
# ---------------------------------------------------------------------------

def _be16(buf: bytes, off: int) -> int:
    return (buf[off] << 8) | buf[off + 1]


def _be16s(buf: bytes, off: int) -> int:
    v = _be16(buf, off)
    return v - 0x10000 if v & 0x8000 else v


def decode_telemetry(payload: bytes) -> dict:
    """Decode the 49-byte 'a' (telemetry) payload.

    Layout matches xzh_lcd.rs build_telemetry_payload.
    """
    if len(payload) < 38:
        raise FrameError(f"telemetry payload too short: {len(payload)}")
    d = {
        'pack_voltage_10mv': _be16(payload, 0),
        'pack_current_10ma': _be16s(payload, 2),
        'soc_pct': payload[4],
        'remaining_wh': _be16(payload, 5),
        'full_cap_wh': _be16(payload, 7),
        'charge_discharge_state': payload[9],
        'cycle_count': payload[10],
        'max_cell_mv': _be16(payload, 11),
        'max_cell_idx': _be16(payload, 13),
        'min_cell_mv': _be16(payload, 15),
        'min_cell_idx': _be16(payload, 17),
        'charge_limit_10ma': _be16(payload, 19),
        'discharge_limit_10ma': _be16(payload, 21),
        'temp_idx_1': _be16(payload, 23),
        'temp_value_1': _be16s(payload, 25),
        'temp_idx_2': _be16(payload, 27),
        'temp_value_2': _be16s(payload, 29),
        'temp_value_3': _be16s(payload, 31),
        'temp_idx_3': _be16(payload, 33),
        'temp_value_4': _be16s(payload, 35),
        'temp_sensor_count': _be16(payload, 37) if len(payload) >= 39 else 0,
    }
    # Convenience floats
    d['pack_v'] = d['pack_voltage_10mv'] / 100.0
    d['pack_i'] = d['pack_current_10ma'] / 100.0
    d['chg_a'] = d['charge_limit_10ma'] / 100.0
    d['dchg_a'] = d['discharge_limit_10ma'] / 100.0
    d['temps_c'] = [
        d['temp_value_1'] / 10.0,
        d['temp_value_2'] / 10.0,
        d['temp_value_3'] / 10.0,
        d['temp_value_4'] / 10.0,
    ]
    return d


def decode_version(payload: bytes) -> dict:
    """Decode the 4-byte 'b' (fw version) payload."""
    if len(payload) < 4:
        raise FrameError(f"version payload too short: {len(payload)}")
    return {
        'major': payload[0],
        'minor': payload[1],
        'patch': payload[2],
        'build': payload[3],
        'version_str': f"{payload[0]}.{payload[1]}.{payload[2]}.{payload[3]}",
    }


def decode_config(payload: bytes) -> dict:
    """Decode the 9-byte 'c' (config summary) payload."""
    if len(payload) < 9:
        raise FrameError(f"config payload too short: {len(payload)}")
    return {
        'ovp_threshold_mv': _be16(payload, 0),
        'ovp_release_mv': _be16(payload, 2),
        'uvp_threshold_mv': _be16(payload, 4),
        'uvp_release_mv': _be16(payload, 6),
        'cell_count': payload[8],
    }


def decode_payload(cmd: int, payload: bytes) -> dict:
    """Dispatch a response payload to the right decoder based on the ORIGINAL request cmd."""
    if cmd == CMD_PING:
        return {}
    if cmd == CMD_TELEMETRY:
        return decode_telemetry(payload)
    if cmd == CMD_VERSION:
        return decode_version(payload)
    if cmd == CMD_CONFIG:
        return decode_config(payload)
    return {'raw': payload.hex()}


# ---------------------------------------------------------------------------
# Streaming frame scanner — pulls whole frames out of a byte stream
# ---------------------------------------------------------------------------

class FrameScanner:
    """Consumes bytes, yields complete frames (SOF..EOF inclusive).

    Tolerates garbage before SOF and resyncs on stray SOFs mid-frame.
    """

    def __init__(self, max_frame: int = MAX_RX_FRAME):
        self.buf = bytearray()
        self.max_frame = max_frame

    def feed(self, data: bytes) -> list[bytes]:
        self.buf.extend(data)
        frames: list[bytes] = []
        while True:
            # Drop anything before the first SOF
            try:
                start = self.buf.index(SOF)
            except ValueError:
                self.buf.clear()
                break
            if start > 0:
                del self.buf[:start]
            # Look for EOF after SOF
            try:
                end = self.buf.index(EOF, 1)
            except ValueError:
                # Incomplete; if the buffer has grown past max_frame, drop it
                if len(self.buf) > self.max_frame:
                    self.buf.clear()
                break
            frame = bytes(self.buf[: end + 1])
            del self.buf[: end + 1]
            frames.append(frame)
        return frames
