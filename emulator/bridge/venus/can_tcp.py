#!/usr/bin/env python3
"""CAN <-> TCP bridge for the virtual GX (runs inside the Venus chroot).

Line protocol, both directions, the cansend format:
    <id>#<hex data>     3 hex digits: standard (11-bit) id,
                        8 hex digits: extended (29-bit) id;
    <id>#R[<dlc>]       a remote frame.
Frames from TCP clients go out on IFACE, with CAN_EFF_FLAG for an extended
id; frames seen on IFACE (the GX's own 0x305/0x307) go to every connected
client in the same format, extended ones as 8 digits. Error frames are not
forwarded.
"""
import socket
import struct
import sys
import threading

IFACE = sys.argv[1] if len(sys.argv) > 1 else "vxcan0"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 2900
FMT = "=IB3x8s"
EFF, RTR, ERR = 0x80000000, 0x40000000, 0x20000000

can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
can.bind((IFACE,))
clients = set()
lock = threading.Lock()


def to_line(cid, dlc, data):
    i = f"{cid & 0x1FFFFFFF:08X}" if cid & EFF else f"{cid & 0x7FF:03X}"
    if cid & RTR:
        return f"{i}#R{dlc if dlc else ''}\n"
    return f"{i}#{data[:dlc].hex()}\n"


def from_line(line):
    i, _, d = line.strip().partition("#")
    cid = int(i, 16)
    if len(i) > 3:
        cid = (cid & 0x1FFFFFFF) | EFF
    elif cid > 0x7FF:
        raise ValueError("standard id above 0x7FF (an extended id has 8 digits)")
    if d[:1] in ("R", "r"):
        return struct.pack(FMT, cid | RTR, int(d[1:], 16) if d[1:] else 0, b"\0" * 8)
    data = bytes.fromhex(d)
    if len(data) > 8:
        raise ValueError("more than 8 data bytes")
    return struct.pack(FMT, cid, len(data), data.ljust(8, b"\0"))


def can_reader():
    while True:
        cid, dlc, data = struct.unpack(FMT, can.recv(16))
        if cid & ERR:
            continue
        line = to_line(cid, dlc, data).encode()
        with lock:
            for c in list(clients):
                try:
                    c.sendall(line)
                except OSError:
                    clients.discard(c)


def client(conn, addr):
    print(f"client {addr} connected", flush=True)
    with lock:
        clients.add(conn)
    buf = b""
    try:
        while True:
            d = conn.recv(4096)
            if not d:
                break
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    can.send(from_line(line.decode()))
                except (ValueError, OSError) as e:
                    print(f"bad frame {line!r}: {e}", flush=True)
    finally:
        with lock:
            clients.discard(conn)
        conn.close()
        print(f"client {addr} gone", flush=True)


threading.Thread(target=can_reader, daemon=True).start()
srv = socket.socket()
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", PORT))
srv.listen(4)
print(f"bridging {IFACE} <-> tcp {PORT}", flush=True)
while True:
    threading.Thread(target=client, args=srv.accept(), daemon=True).start()
