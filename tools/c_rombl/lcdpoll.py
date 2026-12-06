"""Usage: lcdpoll.py SECONDS (on the RS485 host, batlog stopped; diag build on the BMS).
Sample the LCD's Modbus requests on RS485-2 from C's context 0x2000073D
(+0xEA addr, +0xEB fc, +0xEC reg, +0xEE count, +0xF2 exception), read over
RS485-1 with the diagnostic build's RAM window."""
import sys, time, struct
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import peek
b = peek.Bms(peek.Serial("/dev/ttyUSB0"))
for _ in range(10):
    if b.cmd(0xC005):
        break
else:
    sys.exit("diag build does not answer")
CTX = 0x2000073D
lo = (CTX + 0xEA) & ~1          # 0x20000826
w0, nw = (lo - 0x20000000) // 2, 6
seen, seq, last, t0 = {}, [], None, time.time()
n = 0
while time.time() - t0 < float(sys.argv[1]):
    try:
        raw = b.read(w0, nw)
    except Exception:
        continue
    n += 1
    o = CTX + 0xEA - lo
    addr, fc = raw[o], raw[o + 1]
    reg, cnt = struct.unpack_from("<HH", raw, o + 2)
    exc = raw[o + 8]
    key = (addr, fc, reg, cnt, exc)
    if key != last:
        seq.append((round(time.time() - t0, 2), key))
        seen[key] = seen.get(key, 0) + 1
        last = key
print(f"{n} samples in {time.time() - t0:.0f} s")
print("distinct requests (addr fc reg count exception) and how often they appeared:")
for k, v in sorted(seen.items(), key=lambda kv: (kv[0][1], kv[0][2])):
    print(f"  0x{k[0]:02X} FC{k[1]:02d} 0x{k[2]:04X} n={k[3]:3d} exc {k[4]}  x{v}")
print("sequence (first 40 changes):")
for t, k in seq[:40]:
    print(f"  {t:6.2f} s  FC{k[1]:02d} 0x{k[2]:04X} n={k[3]} exc {k[4]}")
