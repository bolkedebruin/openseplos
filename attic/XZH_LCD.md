# XZH-LCD / "Voltronic 485 Protocol"

Reverse-engineered from firmware 48200_APP_V1.43l.
Entry #13 in the protocol dispatch table (19200 baud, RS485).

**This is NOT Modbus.** It uses the Seplos proprietary ASCII frame protocol over
RS485. The name "Voltronic 485 Protocol" refers to the physical layer only.

## Physical Layer

- RS485 UART at 19200 baud (9-bit multiprocessor mode)
- Request/response: display sends command, BMS responds
- Runs on USART2 via `can2_and_rs485_2_init()`

## Frame Format (Seplos ASCII)

```
~20XX46 00LLLL[data...]CCCC\r
```

| Offset | Field | Description |
|--------|-------|-------------|
| 0 | SOF | `0x7E` (`~`) start-of-frame |
| 1-2 | Version | ASCII "20" |
| 3-4 | Address | 2 hex nibbles of device address |
| 5-6 | Command | ASCII "46" (fixed in responses) |
| 7-8 | Padding | ASCII "00" |
| 9-12 | Length | 4 hex nibbles: checksum nibble + 12-bit data length |
| 13..N | Data | Hex-encoded binary payload (each byte = 2 ASCII hex chars) |
| N+1..N+4 | Checksum | 4 hex nibbles = 16-bit `checksum_negate_sum` |
| N+5 | EOF | `0x0D` (CR) |

### Length field encoding

The 4 hex nibbles encode a checksum nibble and 12-bit length:
- Nibble checksum = `(0x10 - (sum of length nibbles)) & 0xF`

### Frame validation (`rs485_validate_frame` at 0x0800B038)

- Checks start marker `0x7E` or `' '` (space)
- Checks for `'F'` end-of-data marker
- Validates length nibble checksum
- Computes and verifies 16-bit frame checksum

## Commands

### `'O'` (0x4F) — Acknowledge/Ping

Empty response (data length = 0). Simple keepalive.

### `'a'` (0x61) — Full Telemetry (98 bytes response)

Main data command. Response payload (all values big-endian):

| Byte Offset | Source | Description |
|-------------|--------|-------------|
| 0x18-0x19 | runtime+0x00 | Pack voltage (raw) |
| 0x1C-0x1D | runtime+0x02 | Pack current (raw) |
| 0x20 | runtime SOC | SOC percentage |
| 0x22-0x23 | runtime+0x2E | Remaining capacity |
| 0x26-0x27 | runtime+0x52 | Full charge capacity |
| 0x2A | runtime state | Charge/discharge state |
| 0x2C | runtime+0x08 | Cycle count (low byte) |
| 0x2E-0x2F | runtime+0x34 | Max cell voltage |
| 0x32-0x33 | runtime+0x38 | Max cell voltage index (+1) |
| 0x36-0x37 | runtime+0x36 | Min cell voltage |
| 0x3A-0x3B | runtime+0x3A | Min cell voltage index (+1) |
| 0x3E-0x4C | runtime limits | Charge/discharge current limits (×4) |
| 0x4E-0x64 | runtime temps | Temperature data with indices |

### `'b'` (0x62) — Firmware Version (4 bytes)

Returns 4 bytes from `config + 0x1E..0x21` (firmware version fields).

### `'c'` (0x63) — Config Summary (9 bytes)

| Field | Source |
|-------|--------|
| OVP threshold | config+0x16 |
| OVP release | config+0x18 |
| UVP threshold | config+0x1C |
| UVP release | config+0x1A |
| Cell count | config+0x22 (1 byte) |

## RX State Machine (`seplos_ascii_frame_parser` at 0x08016780)

- Watches for `0x7E` start byte to reset state
- Accumulates ASCII hex characters (validates 0-9, A-F range)
- At byte offset 12, extracts the 3-nibble data length field
- On `0x0D` (CR), marks frame complete (sets bit 1 in flags)
- Maximum frame size: 0x9F bytes

## TX (`rs485_build_response_frame` at 0x0800B110)

- Constructs full ASCII frame with header, hex-encoded payload, checksum, CR
- Switches RS485 transceiver from RX to TX mode
- Max frame size: 0xA1 bytes (including 0x12 bytes header overhead)

## Key Firmware Addresses

| Function | Address |
|----------|---------|
| rs485_validate_frame | 0x0800B038 |
| rs485_build_response_frame | 0x0800B110 |
| rs485_process_command | 0x0800B2A8 |
| rs485_start_transmit | 0x0800B2F2 |
| seplos_ascii_frame_parser | 0x08016780 |

## Comparison with Other Protocols

| Aspect | XZH-LCD (Seplos ASCII) | Victron CAN | Modbus RTU |
|--------|----------------------|-------------|------------|
| Physical | RS485 @ 19200 | CAN @ 500k | RS485 @ variable |
| Encoding | ASCII hex | Binary CAN | Binary |
| Direction | Request/response | BMS push | Request/response |
| Framing | `~`...`\r` with nibble checksums | 8-byte CAN frames | Slave addr + FC + CRC-16 |
| Data size | 98 bytes (full state) | 8 bytes × 4 frames | Variable per FC |
