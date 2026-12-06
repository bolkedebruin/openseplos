#!/usr/bin/env python3
"""Decompress the .data section from the Seplos 48200 firmware and extract
the protocol dispatch table.

The .data section is LZ-compressed in flash at 0x0801E864 and decompressed
to RAM at 0x20000110 on startup.

Usage: python3 tools/decompress_data.py PATH/TO/48200_APP_V1.43l.hex

The C image is Seplos's and is not in this repository: use your own copy.
The outputs (firmware/data_section.bin, data_section.hex,
dispatch_table.json) are derived from it and stay local (.gitignore).
"""

import struct
import sys
import json
from pathlib import Path


def parse_ihex(path: str) -> dict[int, int]:
    """Parse Intel HEX file into {address: byte} dict."""
    mem = {}
    base_addr = 0
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line.startswith(':'):
                continue
            raw = bytes.fromhex(line[1:])
            byte_count = raw[0]
            offset = (raw[1] << 8) | raw[2]
            rec_type = raw[3]
            data = raw[4:4 + byte_count]

            if rec_type == 0x00:  # data record
                addr = base_addr + offset
                for i, b in enumerate(data):
                    mem[addr + i] = b
            elif rec_type == 0x04:  # extended linear address
                base_addr = ((data[0] << 8) | data[1]) << 16
            elif rec_type == 0x01:  # EOF
                break
    return mem


def read_bytes(mem: dict[int, int], start: int, length: int) -> bytes:
    """Read contiguous bytes from memory dict."""
    return bytes(mem.get(start + i, 0) for i in range(length))


def lz_decompress(data: bytes, output_size: int) -> bytes:
    """Decompress the firmware's custom LZ format (matching lz_decompress at 0x08008294).

    Token byte format:
    - bits[2:0] = literal count N (if 0, next byte is N)
    - bits[7:4] = run length R (if 0, next byte after literals is R)
    - bit[3] = run type: 1=back-reference copy, 0=zero-fill

    Processing:
    1. Copy N-1 literal bytes from input to output
    2. If bit3=1: read offset byte, copy R+2 bytes from output[-offset]
       If bit3=0: write R zero bytes
    """
    out = bytearray()
    i = 0
    while i < len(data) and len(out) < output_size:
        token = data[i]
        i += 1

        # Literal count from bits 2:0
        lit_count = token & 0x07
        if lit_count == 0:
            if i >= len(data):
                break
            lit_count = data[i]
            i += 1

        # Run length from bits 7:4
        run_len = (token >> 4) & 0x0F
        if run_len == 0:
            if i >= len(data):
                break
            run_len = data[i]
            i += 1

        # Copy (lit_count - 1) literal bytes
        for _ in range(lit_count - 1):
            if i >= len(data):
                break
            out.append(data[i])
            i += 1

        # Run: check bit 3
        if token & 0x08:
            # Back-reference copy: read offset byte, copy (run_len + 2) bytes
            if i >= len(data):
                break
            offset = data[i]
            i += 1
            src = len(out) - offset
            for _ in range(run_len + 2):
                if 0 <= src < len(out):
                    out.append(out[src])
                else:
                    out.append(0)
                src += 1
        else:
            # Zero-fill: write run_len zero bytes
            out.extend(b'\x00' * run_len)

    return bytes(out[:output_size])


def extract_dispatch_table(decompressed: bytes):
    """Extract the 21-entry protocol dispatch table.

    ProtocolState layout at RAM 0x20000110:
      +0x00: u8 state (0=idle, 2=active)
      +0x01: u8 _pad
      +0x02: u16 protocol_index
      +0x04: i16 timeout
      +0x06: u16 _pad2
      +0x08: ProtocolDescriptor[21] (24 bytes each)

    ProtocolDescriptor (24 bytes = 6 x u32):
      [0] +0x00: flash_config_ptr
      [1] +0x04: fn_tx_build_a
      [2] +0x08: fn_rx_handler
      [3] +0x0C: fn_tx_build_b (NULL = unidirectional)
      [4] +0x10: fn_rx_parser
      [5] +0x14: fn_telemetry_send
    """
    entries = []
    # ProtocolState is at RAM 0x20000110 = offset 0x110 in decompressed data
    # Descriptors start at +0x08 within ProtocolState
    desc_offset = 0x110 + 0x08
    for idx in range(21):
        base = desc_offset + idx * 24
        if base + 24 > len(decompressed):
            break
        ptrs = struct.unpack_from('<6I', decompressed, base)
        entries.append({
            'index': idx,
            'flash_config_ptr': f'0x{ptrs[0]:08X}',
            'fn_tx_build_a': f'0x{ptrs[1]:08X}',
            'fn_rx_handler': f'0x{ptrs[2]:08X}',
            'fn_tx_build_b': f'0x{ptrs[3]:08X}' if ptrs[3] != 0 else 'NULL',
            'fn_rx_parser': f'0x{ptrs[4]:08X}',
            'fn_telemetry_send': f'0x{ptrs[5]:08X}',
            'bidirectional': ptrs[3] != 0,
        })
    return entries


def extract_flash_config(mem: dict[int, int], addr: int) -> dict:
    """Extract 70-byte ProtocolFlashConfig from flash."""
    raw = read_bytes(mem, addr, 70)
    baud_prescaler = struct.unpack_from('<H', raw, 0)[0]
    flags = struct.unpack_from('<H', raw, 2)[0]
    model = raw[4:36].split(b'\x00')[0].decode('ascii', errors='replace')
    description = raw[36:68].split(b'\x00')[0].decode('ascii', errors='replace')
    version = raw[68:70].decode('ascii', errors='replace')

    baud_map = {0x64: '100k', 0x1F4: '500k', 0x2580: '250k', 0x4B00: '19.2k'}
    bus = 'CAN' if (flags & 1) else 'RS485'

    return {
        'baud': baud_map.get(baud_prescaler, f'{baud_prescaler}'),
        'bus': bus,
        'model': model,
        'description': description,
        'version': version,
    }


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    hex_path = sys.argv[1]
    out_dir = Path(__file__).resolve().parents[1] / 'firmware'
    out_dir.mkdir(exist_ok=True)

    print(f'Parsing {hex_path}...')
    mem = parse_ihex(hex_path)
    print(f'  Loaded {len(mem)} bytes')

    # CRT init table says: src=0x0801E864, dst=0x20000000, size=1428, func=lz_decompress
    # The compressed .data ends at 0x0801EB77 (788 bytes compressed → 1428 bytes decompressed)
    compressed_start = 0x0801E864
    compressed_end = 0x0801EB78  # next init entry starts here
    comp_len = compressed_end - compressed_start
    compressed = read_bytes(mem, compressed_start, comp_len)
    print(f'  Compressed data: {comp_len} bytes at 0x{compressed_start:08X}')

    decompressed = lz_decompress(compressed, output_size=1428)
    print(f'  Decompressed: {len(decompressed)} bytes (loads to RAM 0x20000000)')

    # Save raw decompressed data
    bin_path = out_dir / 'data_section.bin'
    with open(bin_path, 'wb') as f:
        f.write(decompressed)
    print(f'  Saved decompressed data to {bin_path}')

    # Save hex dump
    hex_dump_path = out_dir / 'data_section.hex'
    with open(hex_dump_path, 'w') as f:
        for i in range(0, len(decompressed), 16):
            chunk = decompressed[i:i+16]
            hex_str = ' '.join(f'{b:02X}' for b in chunk)
            ascii_str = ''.join(chr(b) if 32 <= b < 127 else '.' for b in chunk)
            f.write(f'{0x20000000 + i:08X}  {hex_str:<48s}  {ascii_str}\n')
    print(f'  Saved hex dump to {hex_dump_path}')

    # Extract dispatch table
    print('\nProtocol Dispatch Table:')
    entries = extract_dispatch_table(decompressed)

    # Also extract flash config for each entry
    for entry in entries:
        config_addr = int(entry['flash_config_ptr'], 16)
        if config_addr > 0x08000000:
            try:
                cfg = extract_flash_config(mem, config_addr)
                entry.update(cfg)
            except Exception:
                pass

    # Print table
    print(f'\n{"#":>2} {"Baud":>5} {"Bus":>5} {"Model":<28} {"Bidir":>5}  '
          f'{"fn_rx_handler":>14} {"fn_tx_build_b":>14} {"fn_telemetry_send":>18}')
    print('-' * 120)
    for e in entries:
        bidir = 'YES' if e['bidirectional'] else 'no'
        model = e.get('model', '?')[:28]
        baud = e.get('baud', '?')
        bus = e.get('bus', '?')
        print(f'{e["index"]:>2} {baud:>5} {bus:>5} {model:<28} {bidir:>5}  '
              f'{e["fn_rx_handler"]:>14} {e["fn_tx_build_b"]:>14} {e["fn_telemetry_send"]:>18}')

    # Save as JSON
    json_path = out_dir / 'dispatch_table.json'
    with open(json_path, 'w') as f:
        json.dump(entries, f, indent=2)
    print(f'\nSaved dispatch table to {json_path}')

    # Print bidirectional entries in detail
    print('\n\nBidirectional Entries (fn_tx_build_b != NULL):')
    print('=' * 80)
    for e in entries:
        if e['bidirectional']:
            print(f'\nEntry #{e["index"]}: {e.get("model", "?")} ({e.get("description", "?")})')
            print(f'  fn_rx_handler:    {e["fn_rx_handler"]}')
            print(f'  fn_tx_build_b:    {e["fn_tx_build_b"]}')
            print(f'  fn_rx_parser:     {e["fn_rx_parser"]}')
            print(f'  fn_telemetry_send: {e["fn_telemetry_send"]}')


if __name__ == '__main__':
    main()
