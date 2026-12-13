#!/usr/bin/env python3
"""Battery logger for replaying real cycles against the Rust firmware.

Two sources, one JSON-lines file per UTC day (previous days gzipped):

  mqtt    Victron GX values via the local mosquitto bridge (topics arrive as
          victron/N/<portal>/...). The battery service (battery/512) is the
          Seplos BMS as the GX decodes its CAN frames (C firmware SOC, SOH,
          current, voltage, temperature, min/max cell, CVL/CCL/DCL, alarms);
          vebus/275 adds the MultiPlus's own DC current measurement.
  modbus  Optional: the Seplos BMS over its RS485 PC port (USB adapter),
          read-only FC04 0x1000/0x1100 and FC01 0x1200 every POLL_S, plus
          0x1300/0x1400/0x1700 at start and hourly, and OpenSeplos's own
          FC04 0xA000 (settings, status), 0xA00C (version) / 0xA100 (balancing learned per pack)
          every OS_S and 0xA060 (the charge current limit) every CCL_S (C
          answers those with exception 2; a build without 0xA060 is then
          asked every OS_S). Raw frames are stored
          so decoding can be redone later.

Line formats:
  {"t": 1795427585.12, "m": "battery/512/Soc", "v": 73.0}     MQTT value change
  {"t": ..., "q": "0004100000127516", "r": "000424..."}       Modbus request/reply hex (with CRC)
  {"t": ..., "ev": "start", ...}                              events

BMS_ADDR may list several packs on one RS485 bus: "1-4" or "1,2,5" (a bank:
each pack answers its bank address, never 0; `osettings.py --scan`). Every
pack's frames are stored (the request's first byte is the address); Home
Assistant and the firmware log follow the first address only. A bank's own
frames share that bus and wait for quiet: each POLL_S polls the first pack
and one of the others in turn, PACK_GAP_S apart (polling all of them every
second leaves the bank no gap from 8 packs at 19200 or 16 at 115200). The
gap is shorter than the bank's 100 ms hold after a PC frame, so no bank
burst starts between the two requests: with 16 packs (bank_sim, no faults)
11 % of transactions fail at 19200 and 2.1 % at 115200, against 22 % / 8 %
with a 0.2 s gap.

Only value changes are written per MQTT topic. The GX stops publishing
without a keepalive, so this sends one every 30 s (without republish) and a
full republish every 10 min.

Home Assistant (`ha_bms.py`): the polls are also decoded and published
with MQTT discovery (cells, temperatures, balancing, alarms, MOSFETs, the
GX's DVCC limits), and the Rust firmware's log ring is followed (FC04 0x8000
every FW_LOG_S), stored as {"ev": "fwraw"/"fwlog"} lines and decoded with
defmt-print and the ELFs in ELF_DIR.

Environment:
  MQTT_HOST (localhost)  MQTT_PORT (1883)  MQTT_PREFIX (victron)
  PORTAL (auto-detected)  DATA_DIR (/data)
  SERIAL (/dev/ttyUSB0; ignored while absent)  BMS_ADDR (0)  POLL_S (1.0)
  BMS_BAUD (19200; 115200 for packs with OpenSeplos's UART4 setting 0xA008)
  HA (1: publish to Home Assistant)  HA_PREFIX (homeassistant)  HA_BASE (seplos_bms)
  HA_PERIOD_S (10)  FW_LOG_S (10)  ELF_DIR (/elf)  OS_S (60)  CCL_S (10)
"""

import gzip
import json
import os
import shutil
import threading
import time

import paho.mqtt.client as mqtt

MQTT_HOST = os.environ.get("MQTT_HOST", "localhost")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
PREFIX = os.environ.get("MQTT_PREFIX", "victron")
PORTAL = os.environ.get("PORTAL", "")
DATA_DIR = os.environ.get("DATA_DIR", "/data")
SERIAL = os.environ.get("SERIAL", "/dev/ttyUSB0")


def addresses(spec):
    """'0', '1-4', '1,2,5' -> [addresses]."""
    out = []
    for part in spec.split(","):
        lo, _, hi = part.strip().partition("-")
        out += range(int(lo, 0), int(hi or lo, 0) + 1)
    return out


BMS_ADDRS = addresses(os.environ.get("BMS_ADDR", "0"))
BMS_ADDR = BMS_ADDRS[0]  # Home Assistant, the firmware log
BMS_BAUD = int(os.environ.get("BMS_BAUD", "19200"))
PACK_GAP_S = 0.05  # between two packs' requests: under the bank's 100 ms hold


def round_addrs(k):
    """The packs of poll round k: the first, and the k-th of the others."""
    rest = BMS_ADDRS[1:]
    return [BMS_ADDR] + ([rest[k % len(rest)]] if rest else [])
POLL_S = float(os.environ.get("POLL_S", "1.0"))
HA = os.environ.get("HA", "1") == "1"
FW_LOG_S = float(os.environ.get("FW_LOG_S", "10"))
OS_S = float(os.environ.get("OS_S", "60"))
CCL_S = float(os.environ.get("CCL_S", "10"))
HA_BMS = None  # ha_bms.BmsHa, set in main

# Topics (relative to N/<portal>/) worth keeping.
TOPICS = [
    "battery/512/#",
    "vebus/275/Dc/0/#",
    "vebus/275/State",
    "vebus/275/Mode",
    "system/0/Dc/Battery/#",
    "system/0/Dc/Pv/Power",
    "system/0/Ac/Consumption/L1/Power",
]
# Static or noisy battery sub-topics not worth logging.
SKIP = ("/Diagnostics/", "/Devices/", "/Mgmt/", "/Settings/", "/Redetect")


class Writer:
    """Append JSON lines to DATA_DIR/batlog-YYYY-MM-DD.jsonl, gzip on day change."""

    def __init__(self, d):
        self.dir = d
        os.makedirs(d, exist_ok=True)
        self.lock = threading.Lock()
        self.day = None
        self.f = None

    def _open(self, day):
        if self.f:
            self.f.close()
            prev = os.path.join(self.dir, f"batlog-{self.day}.jsonl")
            threading.Thread(target=self._gzip, args=(prev,), daemon=True).start()
        self.day = day
        self.f = open(os.path.join(self.dir, f"batlog-{day}.jsonl"), "a", buffering=1)

    @staticmethod
    def _gzip(path):
        try:
            with open(path, "rb") as src, gzip.open(path + ".gz", "wb") as dst:
                shutil.copyfileobj(src, dst)
            os.remove(path)
        except OSError:
            pass

    def write(self, rec):
        t = rec.setdefault("t", round(time.time(), 3))
        day = time.strftime("%Y-%m-%d", time.gmtime(t))
        line = json.dumps(rec, separators=(",", ":"))
        with self.lock:
            if day != self.day:
                self._open(day)
            self.f.write(line + "\n")


W = Writer(DATA_DIR)


# ------------------------------------------------------------------ MQTT ---

class Victron:
    def __init__(self):
        self.portal = PORTAL
        self.last = {}
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="batlog")
        self.c.on_connect = self.on_connect
        self.c.on_message = self.on_message
        self.c.reconnect_delay_set(1, 30)

    def on_connect(self, c, userdata, flags, rc, props=None):
        W.write({"ev": "mqtt-connect", "rc": str(rc)})
        if self.portal:
            self.subscribe()
        else:
            c.subscribe(f"{PREFIX}/N/+/system/0/Serial")

    def subscribe(self):
        for t in TOPICS:
            self.c.subscribe(f"{PREFIX}/N/{self.portal}/{t}")
        self.keepalive(republish=True)

    def keepalive(self, republish=False):
        if not self.portal:
            return
        payload = "" if republish else json.dumps({"keepalive-options": ["suppress-republish"]})
        self.c.publish(f"{PREFIX}/R/{self.portal}/keepalive", payload)

    def on_message(self, c, userdata, msg):
        parts = msg.topic.split("/", 3)  # victron, N, portal, rest
        if len(parts) < 4:
            return
        if not self.portal:
            self.portal = parts[2]
            W.write({"ev": "portal", "portal": self.portal})
            c.unsubscribe(f"{PREFIX}/N/+/system/0/Serial")
            self.subscribe()
            return
        key = parts[3]
        if any(s in "/" + key for s in SKIP):
            return
        try:
            v = json.loads(msg.payload).get("value")
        except (ValueError, AttributeError):
            return
        if isinstance(v, float):
            v = round(v, 4)
        if HA_BMS:
            HA_BMS.on_gx(key, v)
        if self.last.get(key, object()) == v:
            return
        self.last[key] = v
        W.write({"m": key, "v": v})

    def run(self):
        self.c.connect_async(MQTT_HOST, MQTT_PORT, keepalive=60)
        self.c.loop_start()
        n = 0
        while True:
            time.sleep(30)
            n += 1
            self.keepalive(republish=(n % 20 == 0))


# ---------------------------------------------------------------- Modbus ---

def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return bytes([c & 0xFF, c >> 8])


def frame(fc, reg, n, addr=None):
    f = bytes([BMS_ADDR if addr is None else addr, fc, reg >> 8, reg & 0xFF, n >> 8, n & 0xFF])
    return f + crc16(f)


def reply_len(fc, n):
    return 5 + (n * 2 if fc == 4 else (n + 7) // 8)


POLL = [(4, 0x1000, 18), (4, 0x1100, 26), (1, 0x1200, 144)]
SLOW = [(4, 0x1700, 51), (4, 0x1300, 106), (1, 0x1400, 80)]
# OpenSeplos only (src/comms/modbus/REGISTERS.md): settings / status, and
# balancing learned per pack; 0xA150 (the average cell's resistance per
# temperature band, since 2026-11-28) on its own, so a build without it
# (exception 02) costs only that read.
# 0xA040 (what the SOC estimator learned: the standby drain, capacity
# estimates; since 2026-12-02) on its own as well.
# 0xA00C (the firmware version, since 2.0.0; older builds read 0) on its own
# too, so the settings read stays as it was for every build.
# 0xA050 (the state of health: its source, the measured capacity, since
# 2.1.0) on its own as well, and its parts 0xA0C0 (the plateau step, the
# model, the resistance growth, the confidence; since 2.1.0).
OPENSEPLOS = [(4, 0xA000, 6), (4, 0xA00C, 4), (4, 0xA100, 0x50), (4, 0xA150, 0x10), (4, 0xA040, 0x10),
              (4, 0xA050, 0x10), (4, 0xA0C0, 0x30)]
# The charge current limit and its limiters (0xA060, since 2026-12-06), every
# CCL_S for the 48 h graphs; a build without it (exception 02) only every
# OS_S, so it costs one short reply a minute.
CCL = [(4, 0xA060, 0x48)]


def xfer(port, fc, reg, n, addr=None):
    q = frame(fc, reg, n, addr)
    port.reset_input_buffer()
    tq = time.time()
    port.write(q)
    want, buf = reply_len(fc, n), b""
    while len(buf) < want and time.time() - tq < 0.5:
        buf += port.read(want - len(buf))
        if len(buf) >= 5 and buf[1] & 0x80:
            break
    return tq, q, buf


def fw_reader(port):
    """read(word, n) for ha_bms.FwLog: FC04 0x8000 + word, raw data bytes."""
    def read(word, n):
        _, _, r = xfer(port, 4, 0x8000 + word, n)
        if len(r) != 5 + 2 * n or r[1] != 4 or crc16(r[:-2]) != r[-2:]:
            raise IOError("no log reply")
        time.sleep(0.02)
        return r[3:-2]
    return read


def modbus_loop():
    try:
        import serial
    except ImportError:
        W.write({"ev": "modbus-disabled", "why": "pyserial missing"})
        return
    port = None
    next_slow = {}  # per address
    next_fw = 0.0
    next_os = {}
    next_ccl = {}
    k = 0
    while True:
        if port is None:
            if not os.path.exists(SERIAL):
                time.sleep(10)
                continue
            try:
                port = serial.Serial(SERIAL, BMS_BAUD, timeout=0.05)
                W.write({"ev": "modbus-open", "port": SERIAL, "addr": BMS_ADDRS, "baud": BMS_BAUD})
            except (OSError, serial.SerialException) as e:
                W.write({"ev": "modbus-error", "err": str(e)})
                time.sleep(10)
                continue
        t0 = time.time()
        addrs = round_addrs(k)
        k += 1
        try:
            for i, addr in enumerate(addrs):
                reqs = list(POLL)
                if t0 >= next_slow.get(addr, 0.0):
                    reqs += SLOW
                    next_slow[addr] = t0 + 3600
                if t0 >= next_os.get(addr, 0.0):
                    reqs += OPENSEPLOS
                    next_os[addr] = t0 + OS_S
                if t0 >= next_ccl.get(addr, 0.0):
                    reqs += CCL
                    next_ccl[addr] = t0 + CCL_S
                if i:
                    time.sleep(PACK_GAP_S)
                for fc, reg, n in reqs:
                    tq, q, buf = xfer(port, fc, reg, n, addr)
                    if reg == 0xA060 and len(buf) >= 5 and buf[1] & 0x80:
                        next_ccl[addr] = t0 + OS_S
                    W.write({"t": round(tq, 3), "q": q.hex(), "r": buf.hex()})
                    if HA_BMS and addr == BMS_ADDR:
                        HA_BMS.on_reply(fc, reg, n, buf)
                    time.sleep(0.02)
            if HA_BMS:
                fw = None
                if time.time() >= next_fw:
                    next_fw = time.time() + FW_LOG_S
                    fw = fw_reader(port)
                try:
                    HA_BMS.tick(fw)
                except (OSError, ValueError) as e:
                    W.write({"ev": "ha-error", "err": str(e)})
        except (OSError, serial.SerialException) as e:
            W.write({"ev": "modbus-error", "err": str(e)})
            try:
                port.close()
            except Exception:
                pass
            port = None
            continue
        time.sleep(max(0.0, POLL_S - (time.time() - t0)))


def main():
    global HA_BMS
    W.write({"ev": "start", "mqtt": f"{MQTT_HOST}:{MQTT_PORT}", "serial": SERIAL, "poll_s": POLL_S, "ha": HA})
    v = Victron()
    if HA:
        import ha_bms
        HA_BMS = ha_bms.BmsHa(v.c, W)
        prev = v.c.on_connect

        def on_connect(c, u, f, rc, props=None):
            prev(c, u, f, rc, props)
            c.subscribe(f"{ha_bms.HA_PREFIX}/status")
            HA_BMS.discovery()
            # The broker sent the will ("offline", retained) when the
            # connection dropped: publish availability again on the next poll.
            HA_BMS.online = None
        v.c.on_connect = on_connect
        prev_msg = v.c.on_message

        def on_message(c, u, msg):
            if msg.topic == f"{ha_bms.HA_PREFIX}/status" and msg.payload == b"online":
                HA_BMS.discovery()  # HA restarted
                return
            prev_msg(c, u, msg)
        v.c.on_message = on_message
        v.c.will_set(f"{ha_bms.BASE}/availability", "offline", retain=True)
    threading.Thread(target=modbus_loop, daemon=True).start()
    v.run()


if __name__ == "__main__":
    main()
