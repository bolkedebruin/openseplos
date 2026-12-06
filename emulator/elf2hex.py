#!/usr/bin/env python3
"""Convert ELF to Intel HEX. No external dependencies.

Usage:
    python3 elf2hex.py firmware.elf [-o output.hex]
"""

import struct
import argparse
import sys


def parse_elf_segments(filename):
    """Parse ELF PT_LOAD segments."""
    with open(filename, 'rb') as f:
        e_ident = f.read(16)
        if e_ident[:4] != b'\x7fELF':
            raise ValueError("Not an ELF file")
        if e_ident[4] != 1 or e_ident[5] != 1:
            raise ValueError("Expected 32-bit little-endian ELF")

        hdr = f.read(36)
        e_phoff = struct.unpack_from('<I', hdr, 12)[0]
        e_phentsize = struct.unpack_from('<H', hdr, 26)[0]
        e_phnum = struct.unpack_from('<H', hdr, 28)[0]

        segments = []
        for i in range(e_phnum):
            f.seek(e_phoff + i * e_phentsize)
            phdr = f.read(e_phentsize)
            p_type = struct.unpack_from('<I', phdr, 0)[0]
            p_offset = struct.unpack_from('<I', phdr, 4)[0]
            p_vaddr = struct.unpack_from('<I', phdr, 8)[0]
            p_filesz = struct.unpack_from('<I', phdr, 16)[0]

            if p_type == 1 and p_filesz > 0:
                f.seek(p_offset)
                data = f.read(p_filesz)
                segments.append((p_vaddr, data))
    return segments


def write_intel_hex(segments, outfile):
    """Write segments as Intel HEX format."""
    lines = []
    cur_ext = None

    for base_addr, data in sorted(segments, key=lambda s: s[0]):
        offset = 0
        while offset < len(data):
            addr = base_addr + offset
            ext = (addr >> 16) & 0xFFFF

            if ext != cur_ext:
                # Extended linear address record
                rec = struct.pack('>BHB', 0x02, 0x0000, 0x04) + struct.pack('>H', ext)
                cksum = (~sum(rec) + 1) & 0xFF
                lines.append(':' + rec.hex().upper() + f'{cksum:02X}')
                cur_ext = ext

            local = addr & 0xFFFF
            chunk = min(16, len(data) - offset, 0x10000 - local)
            rec = struct.pack('>BHB', chunk, local, 0x00) + data[offset:offset + chunk]
            cksum = (~sum(rec) + 1) & 0xFF
            lines.append(':' + rec.hex().upper() + f'{cksum:02X}')
            offset += chunk

    lines.append(':00000001FF')  # EOF
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description="Convert ELF to Intel HEX")
    parser.add_argument("elf", help="Input ELF file")
    parser.add_argument("-o", "--output", default=None, help="Output HEX file (default: <elf>.hex)")
    args = parser.parse_args()

    out = args.output or args.elf.rsplit('.', 1)[0] + '.hex'

    segments = parse_elf_segments(args.elf)
    total = sum(len(d) for _, d in segments)
    print(f"Loaded {len(segments)} segments ({total} bytes) from {args.elf}")
    for addr, data in segments:
        print(f"  0x{addr:08X} - 0x{addr+len(data)-1:08X} ({len(data)} bytes)")

    hex_data = write_intel_hex(segments, out)
    with open(out, 'w') as f:
        f.write(hex_data)
    print(f"Wrote {out}")


if __name__ == "__main__":
    main()
