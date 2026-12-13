# What a Victron GX decodes from a CAN-bus BMS

Reference for `victron.rs` and `pylon.rs`. Decoded from Venus OS **v3.85**
(Cerbo GX image `venus-swu-einstein-20261022164917-v3.85.swu`, public at
updates.victronenergy.com), binary `/opt/victronenergy/can-bus-bms/can-bus-bms`
(stripped ARM, "v0.72"): the RX dispatch is at 0x1fd0c, the D-Bus paths are
registered at 0x1e5ac, the 50 ms tick is at 0x20bc4 and TX is at 0x1fa44.
DVCC behaviour comes from `dbus-systemcalc-py`, which is shipped as Python
source. Everything here was read from code unless it is marked *inferred*.

Multi-byte values are little-endian unless marked BE. The GX marks a field
invalid when it holds 0xFFFF (u16) or 0x7FFF (s16), or when it lies past the
frame's DLC. Only 11-bit data frames are used.

## Frames the GX reads (BMS → GX)

`C5` means C protocol entry 5 sends the frame (the Victron protocol, what a
real pack runs); `P` means `pylon.rs` sends it.

| ID | Sent by | Bytes → value | D-Bus path |
|---|---|---|---|
| 0x351 | C5, P | 0-1 u16 /10 V, 2-3 u16 /10 A, 4-5 u16 /10 A, 6-7 u16 /10 V (0 = invalid) | /Info/MaxChargeVoltage, MaxChargeCurrent, MaxDischargeCurrent, BatteryLowVoltage |
| 0x355 | C5, P | 0-1 u16 % (capped at 100), 2-3 u16 % (capped at 100). Bytes 4+ are ignored | /Soc, /Soh |
| 0x356 | C5, P | 0-1 s16 /100 V, 2-3 s16 /10 A, 4-5 s16 /10 °C. The GX computes power | /Dc/0/Voltage, Current, Temperature, Power |
| 0x357 | — | 0-1 s16 /100 V, 2-5 **s32** /10 A, 6-7 s16 /10 °C. Once one arrives, 0x356 is ignored | as 0x356 |
| 0x359 | P | 0-1 alarm bits, 2-3 warning bits (map below). If bytes 5-6 are "PN" with DLC ≥ 7, ProductId = 0xB009 (Pylontech), otherwise 0xB004. Ignored after any 0x35A | /Alarms/*, /ProductId |
| 0x35A | C5, P | 0-3 alarm pairs, 4-7 warning pairs (map below) | /Alarms/* |
| 0x35C | P | Read only when ProductId = 0xB009: ChargeRequest = bit 3, 4 or 5; FullChargeRequest = bit 3. Bits 7 and 6 (charge/discharge enable) are ignored | /Info/ChargeRequest, FullChargeRequest |
| 0x35E | C5, P | Up to 8 printable characters, trailing spaces trimmed. Some names (BYD, Sony, ZCell, DYNESS, PYTES, …) set the ProductId; "PYLON" is not one of them | /Manufacturer, /ProductName |
| 0x35F | C5, P | 2-3 u16 **BE** firmware (major, minor), 4-5 u16 Ah (0 = invalid) | /FirmwareVersion, /Capacity |
| 0x360 | — | byte 0 = 0xFF → ChargeRequest 1 for 30 s | /Info/ChargeRequest |
| 0x370+0x371 | C5 | 8 + 8 characters, 16-character name, kept until the battery is lost | /ProductName |
| 0x372 | C5 | four u16: modules online, blocking charge, blocking discharge, offline. ChargeBlocked = (2-3 ≠ 0), DischargeBlocked = (4-5 ≠ 0) | /System/NrOfModules*, /Alarms/ChargeBlocked, DischargeBlocked |
| 0x373 | C5 | 0-1 / 2-3 u16 mV min/max cell, 4-5 / 6-7 u16 K − 273 min/max temperature | /System/Min/MaxCellVoltage, Min/MaxCellTemperature |
| 0x374-0x377 | C5 | 8-character IDs: min V, max V, min T, max T | /System/MinVoltageCellId, MaxVoltageCellId, MinTemperatureCellId, MaxTemperatureCellId |
| 0x378 | C5 | 0-3 u32 /10 kWh charged, 4-7 u32 /10 kWh discharged | /History/ChargedEnergy, DischargedEnergy |
| 0x379 | C5 | 0-1 u16 Ah | /InstalledCapacity |
| 0x37A/C/E | — | per-module alarm + warning u32, 0x35A layout (strict) | /Diagnostics/Module0..2/Alarms/* |
| 0x37B/D/F | — | 8-character module ID | /Diagnostics/Module0..2/Id |
| 0x380+0x381 | — | 8 + 8 characters | /Serial |
| 0x382 | — | 8-character family name | /Family |
| 0x383+0x384 | — | 8 + 8 characters | /ConnectionInformation (gui-v2: Battery > Details > "Connection information", only when sent) |
| 0x385 | — | u16, bit 0 | /Capabilities/ChargeVoltageControl |

The GX ignores 0x352-0x354, 0x358, 0x35B, 0x35D, 0x361-0x36F and every ID above 0x385.

## Frames the GX sends (GX → BMS), about once a second (*inferred* from the 20 × 50 ms tick)

| ID | Content |
|---|---|
| 0x305 | four u16: sense V×10, I×10 (signed), T×10, SOC×10. All zero unless CanBmsSense is set. Not sent to Sony/Murata batteries, which get 0x306 instead |
| 0x306 | 8 zero bytes. Only for BYD, and for Sony/Murata (6 zero bytes) |
| 0x307 | `12 34 56 78 56 49 43 00` ("…VIC") |

The C Victron protocol ignores all of these: its RX handler, 0x0801D2BC, does nothing.

## Alarms

The GX publishes every alarm path as 0 = ok, 1 = warning, 2 = alarm.

**0x35A** has two bits per item. Pair *n* is bits 2n..2n+1 of the u32: bytes 0-3 are alarms and bytes 4-7 warnings.

| Pair | Path | C5 sets it from | OpenSeplos alarm (warning) |
|---|---|---|---|
| 0 | (general, ignored) | — | — |
| 1 | HighCellVoltage | alarm: cell or pack over-voltage protection **and** the charge-MOSFET failure | cell or pack over-voltage (voltage high) |
| 2 | LowVoltage | warning: cell or pack voltage low | cell or pack under-voltage (voltage low) |
| 3 | HighTemperature | warning: discharge temperature high | discharge, ambient or MOSFET over-temperature (temperature high) |
| 4 | LowTemperature | warning: discharge temperature low | discharge or ambient under-temperature (temperature low) |
| 5 | HighChargeTemperature | warning: charge temperature high | charge over-temperature (temperature high) |
| 6 | LowChargeTemperature | warning: charge temperature low | charge under-temperature (temperature low) |
| 7 | HighDischargeCurrent | warning: discharge current high, or any discharge-side protection | discharge over-current, short circuit, reverse current, their locks (current high) |
| 8 | HighChargeCurrent | warning: charge current high, or any charge-side protection | charge over-current and its lock (current high) |
| 9 | (contactor, ignored) | — | — |
| 10 | (short circuit, ignored) | — | short circuit or its lock (—) |
| 11 | InternalFailure | — | NTC, AFE, MOSFET, wire break, key or aerosol failure (current zero point not calibrated) |
| 12 | CellImbalance | warning: cell difference failure | cell difference failure (cell difference high) |
| 13+ | ignored | C5 sets warning pair 13 to 01 | the same as C5 |

The names are the BMS status bits (`src/config/status_bits.rs`). An OpenSeplos
alarm is a BMS protection or failure; its warning is the BMS alarm for the
same limit (`victron::update_alarms`).

How the pairs are decoded depends on the ProductId:
- **Pylontech (0xB009) and the defaults (0xB004/0xB007):** 01 means active; any other value counts as 0. So the C's "10 = OK" and the Pylon module's "00 = OK" both read as OK.
- **BYD and some others (strict):** 01 = active, 10 = ok, and 00/11 make the item invalid.

**0x359** has one bit per item. It uses the bits in mask 0x199E (bits 1, 2, 3, 4, 7, 8, 11, 12), mapped in that order to:
- HighCellVoltage
- LowVoltage
- HighTemperature
- LowTemperature
- HighDischargeCurrent
- HighChargeCurrent
- InternalFailure
- CellImbalance

A bit in bytes 0-1 means alarm; otherwise a bit in bytes 2-3 means warning.

A change from 0x359 or 0x35A is published only after the same value arrives in 3 frames in a row.

## Connection and timeout

- **Service creation:** the battery service appears on D-Bus when the first 0x359 or 0x35A arrives.
- **Keepalive frames:** 0x351, 0x355, 0x356, 0x357, 0x359 and 0x35A. Each one restarts a timer of 101 ticks (about 5 s).
- **On timeout:** the GX logs "bms timeout" and removes the service, the ProductId and the latched strings. It then ignores CAN for n seconds, where n counts recent timeouts (at most 20, lowered by 1 every 60 s).

## DVCC

- **When DVCC treats the battery as a BMS:** only when /Info/MaxChargeVoltage is valid, so 0x351 is required. DVCC also reads CCL, DCL, BatteryLowVoltage and Capabilities/ChargeVoltageControl.
- **Pylontech quirk:** ProductId 0xB009 (sending "PN" in 0x359) turns on `_pylontech_quirk`:
  - a CVL between 20 and 54 V is replaced by a computed 47–52.8 V;
  - unless CVL > 55 V, CCL is floored at capacity/4;
  - 0x385 bit 0 = 1 switches the quirk off.
  - Since dbus-systemcalc-py f4f65407 (2026-09-30) a 16S pack with CVL > 54 V
    gets Victron's own 3.52 V top-cell loop (`control_voltage`, filtered), unless
    it sets `Capabilities/ChargeVoltageControl`. OpenSeplos does not send "PN", so
    this does not apply (and the user setting `/Settings/SystemSetup/CellVoltageControl`,
    which turns the same loop on for any battery, is off on the real GX).

## What OpenSeplos reports (deliberate differences from C)

| Frame | C V1.43l/V1.5D | OpenSeplos | GX path |
|---|---|---|---|
| 0x35E | "Victron " (the inverter brand, C's brand table) | "Seplos" (the BMS maker) | /Manufacturer |
| 0x35F bytes 2-3 | 00 01 | `FW_VERSION` 02 02 (major, minor of the Cargo version; no room for the patch) | /FirmwareVersion (gui-v2 shows a can-bus-bms version as "v<major>.<minor>" in decimal: v2.2) |
| 0x35F bytes 4-5 | the rated capacity (as 0x379) | the remaining capacity, whole Ah (runtime+0x04, rounded; a bank: its online capacity at the bank's SOC). The GX shows installed / available as 290 / e.g. 217 Ah instead of 290 / 290. /Capacity drives no GX logic here (only the Pylontech quirk's CCL floor reads it) | /Capacity ("Available capacity") |
| 0x380/0x381 | not sent | serial without its two version characters, e.g. "SP05B2401010042", NUL padded | /Serial |
| 0x383/0x384 | not sent | "OpenSeplos ab351" (`FW_NAME` and the first 5 characters of the build id, the git commit; "OpenSeplos ab35+" from a changed tree; NUL-padded). No version: a build between releases carries the last release's version, the commit tells them apart | /ConnectionInformation |
| 0x35A | one alarm and eight warnings (see [Alarms](#alarms)) | every item at both levels: alarm = BMS protection or failure, warning = BMS alarm (see [Alarms](#alarms)) | /Alarms/* |
| 0x351 | C limits (57.6 V) | DVCC (`VICTRON_CVL.md`) | /Info/* |

Checked on the virtual GX (2026-11-26): alarm pairs 2, 7, 11 and warning
pairs 1, 3, 12 give LowVoltage, HighDischargeCurrent, InternalFailure = 2
and HighCellVoltage, HighTemperature, CellImbalance = 1, everything else 0.
Venus only reports battery alarms (console, VRM notifications, the alarm
relay if set up); it does not stop charging or discharging on them, that
stays CCL/DCL = 0.

ProductId stays 0xB004 (Venus's default): only brands in Venus's list
(BYD, Sony, DYNESS, PYTES, BSLBATT via 0x35E, Pylontech via "PN" in 0x359)
change it, and each switches on that brand's quirks. With 0xB004 Venus's
"LG circuit breaker" check applies (`dbus-systemcalc-py/delegates/
lgbattery.py`): battery current exactly 0 while the Multi's DC voltage
differs by more than 10 % switches the Multi off (seen on 2026-11-25 when
the MOSFETs stayed off with CAN running).

