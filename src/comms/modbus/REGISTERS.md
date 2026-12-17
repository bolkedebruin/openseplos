# Seplos BMS Modbus Register Map

Reverse-engineered from firmware 48200_APP_V1.43l.
Modbus slave, RS485 interface.

In the code the function codes, groups and registers go by name: `map.rs`
(`map::group::CONFIG` for 0x1300, `map::command::SYSTEM_RESET` for 0x1518, ...).

## Function Codes

| FC | Description |
|----|-------------|
| 0x01 | Read coils: 0x1200 the status bits (runtime+0x58..0x69, `src/config/status_bits.rs`), 0x1400 the config switches (cfg+0xD4..0xDD) |
| 0x04 | Read input registers: telemetry, config, clock, history, identity, protocol (below) |
| 0x0F | Write coils — config bit writes (0x1400 range); more than one coil saves to flash |
| 0x10 | Write registers — config and commands (see below) |

### Ports

The same register map on RS485 #1 (UART4, the PC port), RS485 #2 (USART2,
the display bus at 0xE0) and the BLE module (USART3, at rt+0x70).
**BLE is read-only** (Rust only, `handler::refuse_on_port`): FC01 and FC04
are answered as on RS485; every other function code (FC0F, FC10, ...)
answers exception 01 and does nothing. The module has no PIN or pairing
(`src/comms/ble.rs`), so anyone in radio range could otherwise write the
config, calibrate, factory-reset, switch the MOSFETs, power off, reset, enter
the bootloader (0x1519), use the bootloader update channel (0xB000) or change
the OpenSeplos settings (bank mode, UART4 baud). C serves BLE with the same
dispatcher as RS485 (0x0800A004 after the AT sequence 0x080093AC), every
write included: a deliberate difference. The phone app's monitoring (FC04
0x1000 / 0x1100, FC01 0x1200) is unchanged.

## BMS-Studio names

Seplos BMS-Studio V2.0.0.1 labels these registers in its database
(`BMS/ProtocolRtu.dat`, table SCA). The buttons send 0x55AA ("off" / simple
commands) or 0xAA55 ("on"):

| Register | BMS-Studio button | Value |
|----------|-------------------|-------|
| 0x1510 | Discharging FETs Off / On | 0x55AA / 0xAA55 |
| 0x1511 | Charging FETs Off | 0x55AA |
| 0x1512 | Current Limit FETs Off | 0x55AA |
| 0x1513 | Precharging FETs On (hidden) | 0xAA55 |
| 0x1514 | Heater FETs On | 0xAA55 |
| 0x1515 | Charging FETs On | 0xAA55 |
| 0x1516 | Running Data Clear | 0x55AA |
| 0x1517 | System Power Off | 0x55AA |
| 0x1518 | System Reset | 0x55AA |
| 0x151B | Parameter Reset | 0x55AA |

`tools/app_parity.py` replays all of the app's requests against C and Rust.

## Read Register Map (FC 0x04)

| Registers | Content | Rust |
|---|---|---|
| 0x1000, 18 | pack: voltage, current, capacities, discharge counter, SOC, SOH, cycles, cell and temperature summary, current limits (runtime+0x00..0x23). The SOH (0x1006) is OpenSeplos's, from the measured capacity (0xA050 below; C: 100 % less 0.1 % per 10 cycles); the cycles (0x1007, BMS-Studio "Cycle times") are OpenSeplos's too: equivalent full cycles, discharged Ah (0x1004 x 10) / rated Ah (cfg+0xB0), whole cycles (rounded down), at most 65000 (`soc::soh::equivalent_cycles`). Deliberately not C's (`cycles_and_soh` 0x0800D448, V1.5D 0x0800D7BC: 1.25 x that, a cycle per 80 % of rated; the development pack 224 against 179). The same number reaches the system block (0x2000/0x2100), the display and BLE | `registers.rs` |
| 0x1100, 26 | 16 cell voltages, 8 cell temperatures, ambient, MOSFET (runtime+0x24..0x57) | `registers.rs` |
| 0x1300, 0x6A | the config (cfg+0x00..0xD3); 0x1359/0x135A are the live full / remaining capacity (C 0x08012022) | `registers.rs`, `handler.rs` |
| 0x1500, 4 | the clock (below) | `handler.rs` |
| 0x1600 | history records (below) | `task.rs`, `src/storage/history.rs` |
| 0x1700, 0x33 | product identity, raw byte order | `handler.rs` |
| 0x1800, 0x24 | the inverter protocol (below) | `pcs.rs` |
| 0x8000, 0x9000 | firmware log and crash record, OpenSeplos only (below) | `src/platform/debug_log.rs` |
| 0xA000, 0x3D | OpenSeplos settings and status, bank mode (below) | `openseplos.rs` |
| 0xA040, 0x10 | what the SOC estimator learned (below) | `openseplos.rs`, `src/soc/learn.rs` |
| 0xA050, 0x10 | the state of health: its source, the measured capacity (below) | `openseplos.rs`, `src/soc/soh.rs` |
| 0xA060, 0x48 | the charge current limit and its limiters (below) | `openseplos.rs`, `src/charge/ccl.rs` |
| 0xA0C0, 0x30 | the state of health's parts: the plateau step, `Q_low`, the model, the resistance growth, the confidence (below) | `openseplos.rs`, `src/soc/soh.rs` |
| 0xA100, 0x60 | balancing learned per pack (below) | `openseplos.rs`, `src/outputs/balance_learn.rs` |
| 0xB000, 0x1B | bootloader update channel: status (below) | `src/platform/bl_update/` |
| 0xC000-0xEFFF | the flash of pages 4-15 (the Rust bootloader's slots and their headers), raw byte order | `src/platform/bl_update/` |

| 0x2000, 26 | system snapshot (C 0x20003D4F, built about once a second by 0x0800C16C): pack voltage, current (0.1 A), remaining / full / rated capacity, discharge counter (u32 each, low word first), 1, any protection active, discharge / charge current limit (0.1 A), CVL and DVL (0.1 V), packs online (1), cycles, SOC, SOH | `system.rs` |
| 0x2100, 22 | snapshot extremes: highest / lowest cell and their indices, pack voltage (twice), temperatures (0.1 °C) and sensor indices, SOC (twice), cycles, SOH, power temperature (three times); for one pack all from itself | `system.rs` |
| 0x2900, 10 | C's SOC state (0x200000A8): charge per tick (10 mA), average temperature, lowest / highest cell, rest cell voltage, 0, temperature / current / combined factor, SOC | `system.rs` |

FC01 0x2200 (0x50 coils) is the snapshot's copy of runtime+0x60..0x69; a
protection also sets its "current high" bit there (C 0x0800C2EA).
Differences from C: Rust builds the snapshot on each read (C's lags by up
to 1 s), and 0x2900 shows V1.5D's standby drain (-5; V1.43l -3) and its
factor tables (all 1.0). Before 2026-11-26 Rust answered these groups with
unrelated runtime bytes.

## Write Register Map (FC 0x10)

The commands take the values `0x55AA` and `0xAA55`; which of the two means
"on" differs per command (table below, from the C disassembly).

### Config Writes (0x1300)

| Register | Description | Notes |
|----------|-------------|-------|
| 0x1300 | BMS configuration | Big-endian, 0x6A words max. Single-register writes apply without flash save; multi-register writes save to flash. Blocked if runtime+0xDC bit3 set. |

How C V1.43l (0x0801235A) / V1.5D (0x08012A6E) handles it, and Rust the same
(`src/config/write.rs`, `src/config/runtime.rs`):

- runtime+0xDC bit3 set (SOC re-estimate pending after factory defaults):
  exception 06, nothing written.
- The words go into the RAM config at word `addr & 0xFF` (0x0801224C);
  `offset + count > 0x6A` or `count == 0`: exception 02, nothing written,
  **but C still clamps, saves and applies** (OpenSeplos changes nothing: `IMPROVEMENTS.md` 18).
- cfg+0xB4 (remaining capacity) is clamped to cfg+0xB2 (full).
- `count != 1`: the RAM config is saved to the page 0x0803E000 (0x08014690:
  56 words + checksum, erase then program in order, up to 50 failed words).
  `count == 1`: RAM only, lost at the next reset unless a later save
  (any multi-register write, FC0F n>1, 0x1800, 0x150D) writes it out.
- The capacity record takes cfg+0xB2 / +0xB4, then apply_config_changes
  (0x0801448C) recomputes capacity and SOC (0x0800A894) and the timers.
- The reply is sent after the save (Rust too: `task::before_reply`).

C has no range or plausibility check on any value. **Rust checks the
result** (`src/config/write.rs`, `check`; also for FC0F 0x1400 and 0x151B):
a write that breaks a rule the current config keeps answers exception 03
(so on RS485 no reply at all, C's rule for 03) and changes nothing, RAM
and flash. The rules (bounds in `write::bounds`):

- cell count 1-16, and a new count only when the AFE's raw cells show it
  (the counted ones >= 1 V, the others <= 0.5 V);
- cell and pack, high side: alarm release < alarm <= OV protection, OV
  release < OV protection; low side: alarm release > alarm >= UV
  protection, UV release > UV protection; cell UV protection >= 2000 mV;
  pack OV protection <= cells x (cell OV + 100 mV), pack UV protection >=
  cells x (cell UV - 100 mV);
- chemistry (C takes a cell OV protection >= 4100 mV as Li-ion, for its
  charge curve and the cells-full voltage): LFP cell OV protection <= 3800
  mV; Li-ion only with a cell high alarm >= 3800 mV and OV <= 4300 mV;
- cell UV failure (cfg+0x24, ends the forced output) 1500 mV up to below
  the UV protection;
- currents: 0 < alarm release < alarm <= OC <= secondary OC, OC <= 320 A
  (the reading's end), discharge the same negative;
- temperatures (charge, discharge, ambient): high alarm release < high
  alarm <= OT, OT release < OT <= 80 °C; low alarm release > low alarm >=
  UT, UT release > UT >= -40 °C; MOSFET: high side, OT <= 120 °C;
- SOC low: alarm release > alarm >= protection, protection release >
  protection, all <= 1000; cell difference and float lock: release below
  the trip point;
- the switches cfg+0xD4 bit1 (cell OV), bit5 (pack OV) and bit3 (cell UV
  protection) may not be cleared; every other switch may.

A rule the current config already breaks (a page written under C) is not
enforced until it holds. The development pack's page and C's defaults keep every
rule. cfg+0xB2/+0xB4 are refreshed
from the capacity record on every read (0x08012022), so a write after a read
saves the live capacities; Rust always takes the live ones as the base.

Values OpenSeplos takes but does not follow below a floor (the config
keeps what was written, BMS-Studio shows it; `src/IMPROVEMENTS.md`):

- "Charge low temperature protection" and its recovery: the protection
  sets below 0 °C whatever the value or its switch, and then releases
  only above 2 °C or the configured recovery, whichever is higher (entry
  50). Both Seplos configs set -10 °C. A write below 0 °C is not refused:
  Seplos's factory defaults (0x151B) carry it.

Status bits with an OpenSeplos meaning (FC01 0x1200):

- the failure "break line" (coil 0x128D): a frozen cell reading (entry
  49), with its failure switch (on in Seplos's defaults). Seplos never
  sets it. Like every failure it opens both MOSFETs and sets CCL and DCL
  to 0; it clears when the cell's reading moves again.
- the SOC low alarm and protection (coils 0x1272, 0x1273) stay clear until
  the SOC is an estimate: the capacity record's at start, or the SOC
  task's first step (entry 52).
- the cell and pack OV protections (coils 0x1249, 0x124D) are released by
  a discharge current only below their protection thresholds (entry 48).

### Commands (0x1500)

| Register | Command | Values | Notes |
|----------|---------|--------|-------|
| 0x1500 | Set RTC time | 4 regs: `[year LE, month, day, hour, min, sec, 0xFF]` | Requires config+0xDA bit4 (RTC enabled), else exception 01. Weekday is always stored as 2. FC04 0x1500 n=4 reads it back as `[year LE, month, day, hour, min, sec, sec]`. See `src/storage/rtc.rs`. |
| 0x1504 | History timed recording | 9 regs: start time (4, 0x1500 format), end time (4), interval in s (1 reg, its bytes little-endian: BMS-Studio sends `[100, 0]` for 100 s) | Requires config+0xDA bit4, else exception 01. Interval 0 stops, otherwise runtime+0x6A bit4 is set: a record every interval while the time is after start and up to end, then bit4 clears. Exception 03 if start <= end and interval > 14400 (the schedule is stored anyway); start > end is not checked. RAM only, as C (0x0801245A). |
| 0x150D | Zero-current calibration | 1 register, any value | C 0x0800A714. Exception 03 unless the filtered current rt+0x8B is within +-39.99 A. With cfg+0xD9 bit5 set: calibration page +0x20 (offset) = raw gauge reading rt+0x9A, page 0x0803F000 saved, rt+0x65 bit5 cleared, config page saved; with bit5 clear: OK, nothing done. Rust (deliberate, `src/config/secondary.rs` `bounds`): within +-2 A only, and an offset worth at most 2 A at the board's gain, else 03: C's +-40 A let repeated zeroings walk the offset anywhere. |
| 0x150E | Current gain calibration | 1 register: the real current, i16, 10 mA | C 0x0800A6C4. Only for -14000..-6000 (a 60..140 A discharge) within 40 A of rt+0x8B, else exception 03; then gain (+0x22) = real x gain / measured, page saved. Rust: also the real current within 10 % of the measured one, and the new gain 10000-40000 (0.5-2x C's default; the development pack 25364), else 03. |
| 0x150F | Cell voltage calibration | 1 register: the real cell voltage, mV | C 0x0800A774. Every displayed cell (rt+0x24, cfg+0x02 of them) within 50 mV, else exception 03; then gain_i = (gain_i x real + cell/2) / cell, page saved. Rust: every new gain 4500-5500 (+-10 %), else 03 and nothing saved: in C each round moves the cells up to 50 mV, without end. |
| 0x1510 | MOSFET test: discharge | 0x55AA "Discharging FETs Off" / 0xAA55 "Discharging FETs On" | Sets / clears runtime+0x6A bit1: the discharge MOSFET off for 300 s |
| 0x1511 | MOSFET test: charge | 0x55AA "Charging FETs Off" | 0x55AA: sets bit2 (charge and current-limit MOSFETs off for 300 s), clears bit7. 0xAA55: clears bit2 and bit7 |
| 0x1512 | MOSFET test: current limiter | 0x55AA "Current Limit FETs Off" | Sets / clears bit3: the limiter bypassed for one tick |
| 0x1513 | MOSFET test: precharge | 0xAA55 "Precharging FETs On" (hidden) | 0xAA55 sets bit6, 0x55AA clears it. Nothing in V1.43l reads bit6 |
| 0x1514 | MOSFET test: heater | 0xAA55 "Heater FETs On" | 0xAA55 sets bit5 (heater MOSFET on for 300 s), 0x55AA clears it. OpenSeplos: the heater stays off during an over-temperature protection or an NTC failure (IMPROVEMENTS.md 39) |
| 0x1515 | MOSFET test: charge on | 0xAA55 "Charging FETs On" | 0xAA55 sets bit7 and clears bit2; 0x55AA clears both. Nothing in V1.43l reads bit7 |
| 0x1516 | Running Data Clear | 0x55AA | C 0x080127BC: empties the history ring, zeroes the discharge counter (0x1004, so the cycles 0x1007 too), its accumulator and runtime+0x8E (the UV override counter), saves the RTC block. Rust the same (`src/soc/discharge_counter.rs`; the RTC block is saved within 100 ms). |
| 0x1517 | System Power Off | 0x55AA | Sets runtime+0x6A bit0 and shutdown_command_state (runtime+0x90) = 2 (C 0x08012786). No reset: the pack goes to state 0x20 (shutdown). |
| 0x1518 | System Reset | 0x55AA | Copies remaining capacity to the EEPROM record and saves, then resets ~100 ticks after the reply (port ctx+0x100, SYSRESETREQ at 0x08013650). |
| 0x1519 | Enter bootloader | 0x55AA | Erases flash page 0x0803D000 (the bootloader's "application valid" marker, page erase 0x0800C3F4), then as 0x1518 (C 0x08012838). UpdateBMS "Online Upgrade" sends it first; the reset then lands in the bootloader's download mode. Rust: same (`src/platform/boot.rs`). |
| 0x151A | All MOSFET tests | 0x55AA / 0xAA55 | C 0x08012878: 0x55AA sets runtime+0x6A bits 1-3 (as 0x1510-0x1512 together) and runtime+0x90 (shutdown_command_state) = 1; 0xAA55 clears them and sets runtime+0x90 = 0. Not in BMS-Studio |
| 0x151B | Parameter Reset (factory reset) | 0x55AA (other: 03; n != 1: 02) | C 0x080128FE -> 0x08014614: factory defaults (0x0801E5D4) with cfg+0xD9 bit5 kept, saved to flash; capacity record to its defaults (0x0801E6B8: 200.00 / 100.00 Ah, history empty, cycles 0); runtime+0xDC bit3 (SOC from OCV next); apply_config_changes. Note: the defaults set protocol 0 (Pylon). Rust: the same; the SOC comes from its own estimator. Rust only: the defaults go through the config check (0x1300 above), so a pack whose AFE does not show 16 cells answers 03 and keeps its config. |
| 0x151C | Aerosol level (bus) | 0x55AA=level 0, 0xAA55=level 1 | Sets runtime+0xDD bit7 (updated) and bit6 (level), the aerosol contact level for "LCD display" setups; see below. |
| 0x151D | Buzzer beep | 0xAA55 | Sets runtime+0xDE bit3: one 2 s beep (`src/outputs/alarm_outputs.rs`). Any other value: a normal reply, nothing done (V1.5D 0x0801307A; the LCD may write it). |

Every command 0x150D-0x151D takes exactly one register; any other count is
exception 02 (C V1.43l 0x08012512..0x08012994).

### LE Config Writes (0x1700)

| Register | Description | Notes |
|----------|-------------|-------|
| 0x1700 | Product identity (calibration page +0x28) | Raw byte order, 0x33 words max (`offset + count > 0x33`: exception 02). C 0x0801299A: the page 0x0803F000 is saved after every write, also after exception 02. The serial's first two characters (+0x50) are the firmware version: C puts its "15" back at every start and after config writes (0x080144FE), Rust its own `FW_VERSION`, major and minor as one digit each ("20" for 2.0.x; the full version is at FC04 0xA00C). |

### PCS Protocol (0x1800)

FC04 0x1800 n=35 ("Acquire PCS-Control-Info") returns the active inverter
protocol: u16 index (LE), u16 baud kbps (BE), 32 B inverter model, 32 B
protocol name, 2 B version (C RAM 0x200010C4). BMS-Studio sets the protocol
with FC10 0x1800 n=1.

**Deliberate difference** (`pcs.rs`, IMPROVEMENTS.md 25): C reports its 25
inverter models; OpenSeplos's blocks say what it runs, in C's format and
with C's numbers:

| cfg+0xD0 | Model | Protocol |
|---|---|---|
| 0 | Pylon inverters | Pylon CAN 1.2 |
| 5 | Victron GX | Victron CAN 3.85 |
| every other (the RS485 entries 8-15, 17, 18 included) | runs as Pylon | Pylon CAN 1.2 |

The LCD (slave 0xE0) gets entries 0-5 and "over cnt" at 6. Its numbers are
C's: it downloads the list only at its power-up, so after a flash it still
writes the previous firmware's numbers. BMS-Studio does not download the list: its dropdown is its own table
(`ProtocolRtu_BMS.dat`, table `PCT`, IDs = C's numbers), so it keeps
offering every C entry; it shows the model, name and version ("x.y") it
reads here.

| Register | Description | Notes |
|----------|-------------|-------|
| 0x1800 | Set the inverter protocol | 1 register (else exception 03). C V1.43l 0x080129B0 / V1.5D 0x080130C4: cfg+0xD0 = value, config page saved; the protocol scheduler switches to it at run time. Rust: saved, applied; Pylon <-> Victron switch at once, another bus (RS485 entries) at the next start. From the LCD port also the query flag (`src/comms/modbus/pcs.rs`). |
| 0x1823 | LCD protocol-list query | 1 register. From the LCD port (0xE0): FC04 0x1800 there returns that entry of the list above, "over cnt" past it (`pcs.rs`). No flash save. |

### Flash pages (Rust)

The config page 0x0803E000 and the calibration page 0x0803F000 are written
in C's format (C reads them after a downgrade). Rust writes the same words
first to a backup page (0x0803E800 / 0x0803F800, erased and unused in C),
then to the main page, and reads each back. A power cut during a save leaves
the old main page or the new backup; at the next start a bad main page is
replaced by its backup (`src/config/store.rs`). C in the same case loads
and writes its factory defaults.

A save whose page is already in flash (a tool repeating the same write)
erases and programs nothing (Rust only; C erases its page at every
save, 20-40 ms of stalled CPU and a page erase each).

## Runtime Flag Byte (offset 0x6A — request_flags)

Names in `src/config/status_bits.rs` (`request`). The MOSFET tests clear
themselves after 300 s (`mosfet_drive::force_off_timers`, C 0x0800E888).

| Bit | Function | Set by |
|-----|----------|--------|
| 0 | Power-off request, consumed by the emergency shutdown check | 0x1517 |
| 1 | Discharge MOSFET off | 0x1510, 0x151A |
| 2 | Charge and current-limit MOSFETs off | 0x1511, 0x151A |
| 3 | Current limiter bypassed (one tick) | 0x1512, 0x151A |
| 4 | History timed recording active | 0x1504 |
| 5 | Heater MOSFET on | 0x1514 |
| 6 | "Precharging FETs On" (not read) | 0x1513 |
| 7 | "Charging FETs On" (not read) | 0x1515 |

## Shutdown/Fault Flags (offset 0xDE — shutdown_flags)

Names in `src/config/status_bits.rs` (`shutdown`).

| Bit | Function | Set by | Cleared by |
|-----|----------|--------|------------|
| 0 | Shutdown requested | `fault_timeout_shutdown`, `emergency_shutdown_check` | `process_protection_logic` (after sleep/wake) |
| 1 | Deep sleep mode | `emergency_shutdown_check` | `process_protection_logic` |
| 2 | Precharge relay fault | `process_signal_check` (relay stuck >1500 ticks) | `sleep_and_wake_handler` |
| 3 | Buzzer beep (one-shot) | 0x151D | `src/outputs/alarm_outputs.rs` (after the beep) |
| 4 | Cells-full latch: no charging, CVL held at the pack voltage | the charge curve at 0 A, or 30 min at rest above the full voltage (`src/charge/cells_full.rs`) | top cell below cfg+0x18 and SOC below cfg+0xA6 (as V1.5D) |

## History (FC04 0x1600)

BMS-Studio "History" screen, C 0x080176AC, `src/storage/history.rs`. Needs
config+0xDA bit4, else exception 01. The register count is a command:

| Count | Reply |
|-------|-------|
| 0x55AA | newest record |
| 0xAA55 | the next older one |
| other | the current record again |

Exception 0x81 when there is no (further) record, 05 when the EEPROM read
fails. The reply is 80 bytes: records still left (u32 BE), then the record
from byte 4.

Record layout (C 0x08015468):

| Bytes | Content |
|-------|---------|
| 4-5 | year (u16 LE) |
| 6-10 | month, day, hour, minute, second |
| 11 | 0xFF |
| 12-21 | runtime 0x60..0x69 (state, alarm, MOSFET and failure bytes) |
| 22-27 | pack voltage, current, remaining capacity (u16 BE) |
| 28-59 | 16 cells (u16 BE) |
| 60-75 | cell temperatures, padded to 8 with 2731 (0 °C) |
| 76-79 | ambient and power temperature |

Records are written once an hour, and within a second of a change in the
state/alarm bytes (C 0x0800EA98), or on the 0x1504 schedule. They go to a ring of 512 slots of 128 bytes
in the I2C EEPROM at 0xA0 on the RTC bus. Count and head are in the RTC
block at register 0x14 (+0/+2). 0x1516 "Running Data Clear" empties the ring.

## Aerosol input (0x151C)

0x151C is **not** a bootloader entry (an earlier reading of this register).
It feeds the aerosol fire-suppression contact level over the bus, for setups
where config+0xDC bit1 ("LCD display") is set: 0x55AA = level 0, 0xAA55 =
level 1, written to runtime+0xDD bit6 with bit7 as "updated". The level
expires 2 s after the last write. Without bit1 the level comes from the pin
GPIOA bit3. Enabled by "Aerosol detection function" (config+0xDC bit5),
polarity by "Aerosol normally disconnected mode" (bit6); the result is
"Aerosol alarm", coil 0x128F = runtime+0x69 bit7, which opens both MOSFETs.
C: tail of 0x0800D0E0. Rust: `src/protection/aerosol.rs`.

## Bootloader entry (0x1519)

UpdateBMS ("Online Upgrade") writes 0x1519 = 0x55AA. The application erases
the flash page 0x0803D000 (the bootloader's "application valid" marker),
saves the EEPROM and resets; the bootloader then waits for the download
(RFL/WFE/WFD/WFG frames, see `emulator/bridge/bootloader_emu.py`). Rust:
`src/platform/boot.rs`.

### Flash Memory Layout

```
0x08000000  ┌──────────────┐
            │  Bootloader  │  32KB (0x8000) — not in our dumps
0x08008000  ├──────────────┤
            │  Application │  up to 0x0803D000 (C V1.43l ~87KB)
0x0803D000  ├──────────────┤
            │  Marker page │  erased by 0x1519 -> bootloader waits
0x0803E000  ├──────────────┤
            │  Config      │  0x0803E000 main, 0x0803F000 secondary
0x08040000  └──────────────┘
```

## OpenSeplos settings and status (FC04 / FC10 0xA000, Rust only)

Not in C (it answers these with exception 2). `openseplos.rs`,
`src/storage/settings.rs` (kept twice in the EEPROM, at 88 after the
full-charge record and in the tail of history slot 9, with a sequence
number and CRC-32: the map in `src/storage/history.rs`), reader / writer
`tools/osettings.py`. A read stays within
0xA000-0xA03C.

| Register | Access | Content |
|---|---|---|
| 0xA000 | R/W | full-charge request: ask the inverter for a full charge (Victron 0x360, Pylon 0x35C bit 3) when the last one is this many days ago; 0 = never; default 15, at most 365. In force at once (the CAN task re-reads its DVCC config) and saved |
| 0xA001 | R | whole days since the last full charge (DVCC's count, restored across restarts; without a saved full charge, since the first start, `src/storage/full_charge.rs`; 0xFFFF until DVCC runs) |
| 0xA002 | R | 1 while the request goes out |
| 0xA003 | R/W | manual full-charge trigger: write 1 to start it (it goes out at once; in float after the re-bulk; the full charge is due), 0 to stop it. Reads 1 until the charge it asks for ends. Not kept across a restart (`osettings.py --request-now` / `--request-stop`) |
| 0xA004 | R | DVCC's phase: 0 bulk, 1 absorption (at CVL, or the top cell regulated), 2 float; 0xFFFF while DVCC does not run (`src/charge/dvcc_log.rs`) |
| 0xA005 | R | why the last float started: 0 none yet, 1 balanced, 2 absorption time, 3 cell stop, 4 tail current, 5 top-cell tail (`dvcc::FloatReason`) |
| 0xA006 | R/W | bank mode (the pack-to-pack protocol, `src/bank/DESIGN.md`) and its link, the build's one: 0 off (default); 3 on RS485 #1 (UART4: the bus shared with the PC, "UART4 shared" below), or in a `bank-can` build 1 on CAN. Bit 0 on, bits 1-2 the link (2, RS485 #2, reserved: not built), bits 3-7 reserved. Saved in the settings record (byte 5); in force at the next start (`osettings.py --bank on`, `--bank can`). Other values, the other build's link too: exception 03. A record holding the other build's link runs no bank and reads 0 (logged at start-up) |
| 0xA007 | R/W | the RS485 bank's slots, the most packs it holds: 0 (16, the default) or 2-16; every pack of the bank the same (settings record byte 6 bits 0-5; `--bank-slots`). The link runs at the UART4 baud (0xA008) |
| 0xA008 | R/W | UART4 baud / 100: 192 (19200, the default) or 1152 (115200). Saved in the settings record (byte 6 bits 6-7); in force at the next start (`osettings.py --uart4-baud 115200`). **Safe mode always runs 19200.** "UART4 shared" below |
| 0xA009 | R/W | what replaces the backstop on the raw voltage (`src/charge/ccl.rs`; the backstop, `src/charge/derating.rs` `ChargeCurve`: a C-rate of the rated capacity by the room below DVCC's cell stop, 1C from 100 mV below it down, 0.3C at 50 mV, 0.1C at 10 mV, 0 at the stop): 0 auto (the default: the backstop on the cell voltage less I x R and the state-of-power limit, while the resistance is believed, else the backstop on the raw voltage), 1 off (the backstop on the raw voltage; C's curve there before 2026-12-06), 2 the compensated curve only, 3 the state-of-power limit only. In force at once; saved (`charge::ccl::Record`, EEPROM, history slot 8's and 11's tails; `osettings.py --ir-mode`) |
| 0xA00A | R/W | the cold C-rate limit: 0 on (the default), 1 off. In force at once; saved with 0xA009 (`--cold-limit`) |
| 0xA00B | W | write 1: forget the learned resistances (relative per cell, the average cell's per band, their spread, the baselines), e.g. after a busbar repair; logged; reads 0 (`--reset-resistance`) |
| 0xA00C-0xA00F | R | the firmware's version (since 2.0.0; older builds read 0): major, minor, patch, flags (bit 0 a pre-release, e.g. 2.1.0-rc.1; bit 1 a V10 board's build, bit 2 a 48100 build: neither the 48200-v11 build, bit 1 the 48200-v10, bit 2 the 48100-v11 (also 2.2.1's single 48100 build), both the 48100-v10; `src/board.rs`). The `openseplos` package version in `Cargo.toml` (`FW_VERSION_STR`, `src/lib.rs`); the exact build is the build id in the log header (FC04 0x8000). batlog reads 0xA000 x 16 to get it with the settings; `rust_log.py`, `osettings.py` and `install_openseplos.py` print it with the build's board as "2.2.1 48200-v11 (build a2ccc70)" |
| 0xA010-0xA029 | R | bank status, below (all 0 with bank mode off) |
| 0xA02A | R | the inverter on CAN: bit 0 connected (its keepalive, 0x305 or 0x307, within 10 minutes; the standby time does not count then, IMPROVEMENTS.md 54), bit 1 heard since the start; also outside bank mode (`power::shutdown::inverter_word`) |
| 0xA02B-0xA02F | R | 0 |
| 0xA030-0xA03C | R/W | the bank's system block, below (bank mode only) |

FC10 writes one register: 0xA000, 0xA003, 0xA006, 0xA007, 0xA008, 0xA009, 0xA00A,
0xA00B, 0xA0DE ("in service since", below), and in bank mode 0xA031-0xA03C (never over BLE: read only). Another address or count is exception 02; a value out of
bounds (0xA000 above 365, 0xA003 above 1, 0xA006 not 0 or the build's link, 0xA007
not 0 or 2-16, 0xA008 not 192 or 1152, 0xA009 above 3, 0xA00A above 1, 0xA00B not 1, 0xA0DE above 36524, a block field the block would not take) is exception 03, which the RS485 ports do not send
(no reply, as C does for every exception 03); a block write while the last
one still waits for the CAN task is exception 06.

**In bank mode** the full-charge request days are the bank's (system block
field 2): a write to 0xA000 goes to the master, as a write to 0xA032. The
reply only says it was queued; 0xA020 has the result. Every pack applies
the bank's value when the block reaches it (`storage::settings`, saved).

### Bank status (FC04 0xA010, Rust only, bank mode)

`src/comms/can/bank_link.rs` (`STATUS`, published by the CAN task at most
every 100 ms), `osettings.py` shows it.

| Register | Content |
|---|---|
| 0xA010 | role: 0 bank mode off, 1 listening, 2 follower, 3 candidate, 4 master |
| 0xA011 | own address: 0 none yet, 1-16, 0xFE none free (a 17th pack: silent) |
| 0xA012-0xA015 | NAME (u64, high word first; from the MCU UID and the serial) |
| 0xA016 | the master's address (0 none) |
| 0xA017 | packs online (this one included) |
| 0xA018 | packs offline (seen since the start, stale now) |
| 0xA019-0xA01A | the system block's epoch (u32, high word first) |
| 0xA01B-0xA01C | its CRC-32 |
| 0xA01D-0xA01E | its system id |
| 0xA01F | flags: bit 0 this pack's block was replaced by the master's (foreign, newer or conflicting; the heartbeat's CONFIG_FLAG), bit 1 another pack has this NAME (kept until a restart), or two packs on the bus share one (while the bank's charge limit is 0 for it), bit 2 the block is not the master's (yet), bit 3 no address free, bit 4 the block's inverter protocol is not the one running (it changes while this pack is not master), bit 5 hears the inverter (0x305/0x307, stable) |
| 0xA020 | the last settings write (0xA000 or 0xA031-0xA03C): 0 none, 1 pending, 2 done (the bank has it), 3 superseded (a later write, or the other side of a healed split), 4 rejected by the master, 5 timeout, 6 busy |
| 0xA021 | the bank's CVL, 10 mV (what the master sends in 0x351) |
| 0xA022, 0xA023 | the bank's CCL and DCL, 0.1 A (packs with that FET on x the most limited pack) |
| 0xA024 | the bank's SOC, 0.1 % (capacity weighted) |
| 0xA025 | alarms (for the user, Home Assistant): bit 0 no address free (a 17th pack: silent on the bus, FETs on, its current, capacity and SOC not counted by the bank), bit 1 another pack has this NAME, bit 2 the settings record could not be read at start-up and a bank was heard: a bank member for this run, nothing of it saved, bit 3 the bank's charge limit is 0 because every charging pack is on its current limiter and the limiter current (0xA03C) is not set, bit 4 UART4 has carried only unreadable traffic for 5 minutes: the wrong baud here or on the PC, most likely (logged once; the pack keeps its bank frames off UART4 meanwhile; `bus::unreadable_alarm`), bit 5 a pack was lost (silent past its 10 s grace) with its charge path open: the bank's charge limit is 0 until it is heard again, an update or a reset goes to it, or the bank restarts (`bank::aggregate`) |
| 0xA026 | the link running: 0 CAN, 1 RS485 on UART4 |
| 0xA027 | RS485: the link's state, 0 active, 1 error-passive, 2 bus-off, 3 blocked (frames found no turn for two periods: a jammed bus, or the PC tools' hold: an update); bit 8 the transceiver's echo heard (expected 0: the transceivers most likely do not hear themselves) |
| 0xA028 | RS485: the error counter (+8 a collision of our burst, -1 a good echo) |
| 0xA029 | RS485: collisions of our bursts since the start (wrapping) |

### The system block (FC04 / FC10 0xA030, Rust only, bank mode)

The bank-wide settings (`bank::sysconfig`), the same on every pack. A
write on any pack goes to the master, which applies it and sends it to all
(`Inputs::write`). Bounds as `bank::sysconfig`; float below absorption.

| Register | Field | Applied |
|---|---|---|
| 0xA030 | layout version (2), read only | - |
| 0xA031 | inverter protocol (C table index, 0-20; 5 Victron) | taken over by a pack while it is not master; a master keeps the one it runs until it stops being master or restarts (a protocol change never happens under a running inverter). cfg+0xD0 (0x1800, 0x1368) mirrors it: a write of 0x1800 or of the config page with another protocol is a write of this field, and cfg+0xD0 goes back to the bank's value if it fails |
| 0xA032 | full-charge request days (0-365) | yes, as 0xA000 |
| 0xA033 | absorption cell voltage, mV (3400-3650) | yes: DVCC's absorption (`limits::apply_dvcc_block`), at most 35 mV below each pack's own cell stop |
| 0xA034 | float cell voltage, mV (3300-3450) | yes, at most the absorption |
| 0xA035 | longest absorption, min (10-360: DVCC's long absorption, 6 h; 1440 before 2026-12-06) | yes |
| 0xA036 | float after balanced, s (0-3600) | yes |
| 0xA037 | tail current per pack, 0.1 A (0-500) | yes |
| 0xA038 | top-cell target, mV (0 the pack's own, 3400-3650) | yes, at most 15 mV below each pack's own cell stop; 0 takes that (a block cannot turn the regulation off) |
| 0xA039 | bank CCL cap, 0.1 A (0 none) | yes: caps the CCL the master sends |
| 0xA03A | bank DCL cap, 0.1 A (0 none) | yes |
| 0xA03B | flags (bit 0 SOC taper) | yes |
| 0xA03C | limiter current per pack, A (0-100; 0 = not known, the default): what one pack's charge current limiter passes. A pack charging through its limiter adds at most this, its CCL and the current it measures to the bank's CCL (`bank::aggregate`). **At most the measured limiter current** (`bank/DESIGN.md`, "Aggregation") | yes |

A new bank's block starts from the first master's: its inverter
protocol (cfg+0xD0), full-charge request days and the DVCC targets it
derives from its config (`limits::dvcc_config`), never the protocol's
built-in defaults, so turning bank mode on does not change how it charges.
The DVCC fields replace what a pack derives; its current limits and curve,
its cell stop below its own alarm, its temperature windows and its
protection stay its own. The pack's protection, calibration and config
page are never sent or changed by the bank.

## SOC learned (FC04 0xA040, Rust only)

Read only (`src/soc/learn.rs`, `src/soc/system.rs`). The standby drain the
SOC count adds (the current reading misses ~1-1.4 Ah a day on the real
pack: the BMS's own supply, the dead band), learned at each full sync from
how far the count was off; the open interval it learns from; the capacity
learning's estimates and last anchor (`src/soc/capacity.rs`; the learned
capacity itself is 0x1003). Reader: `tools/osettings.py --learned`. A read
stays within 0xA040..0xA04F; 0x8000 in an i16 field means none. Older
builds answer exception 02.

| Register | Content |
|---|---|
| 0xA040 | format (1) |
| 0xA041 | standby drain counted, mA (50 until one is learned; 0-300) |
| 0xA042 | drain estimates taken (one per clean full-to-full interval: 12 h or more, 10 % of the capacity discharged, no restart without its state restored) |
| 0xA043 | the last estimate, mA, i16 (before the moving average; limited to 0-300) |
| 0xA044 | the count's error at that full sync, 10 mAh, i16 (+ = SOC read high) |
| 0xA045 | that interval's running time, 0.1 h |
| 0xA046 | 1 while an interval is open (0: waits for the next full sync, after a start without a clean record) |
| 0xA047 | the open interval's running time, 0.1 h |
| 0xA048 | the charge counted in it, 10 mAh, i16 (charge efficiency and drain applied) |
| 0xA049 | the discharge in it, Ah |
| 0xA04A | capacity estimates taken |
| 0xA04B | the last capacity estimate (before the moving average), Ah x 100; 0 none |
| 0xA04C | the capacity learning's last anchor: SOC, 0.1 % (1000 full, else a rest anchor); 0xFFFF none |
| 0xA04D | the charge counted since that anchor, 10 mAh, i16 |
| 0xA04E | 0 |
| 0xA04F | what this start restored from the EEPROM record: 0 not read yet, 1 nothing (defaults), 2 the learned values only, 3 all (a clean record, saved before a deliberate reset or power-off at most 1 h before) |

**The record** (two copies, EEPROM 976..1024 and 1360..1408, the tails of
history slots 7 and 10, the newer valid one used, `src/storage/copies.rs`;
C never touches them; 48 bytes, little-endian): "SL", version 1, flags (bit0 clean:
saved before a deliberate reset or power-off; bit1 an interval open); +4
drain (mA), +6 drain estimates, +8 last estimate (mA, i16), +10 its count
error (10 mAh, i16), +12 its interval (0.1 h), +14 capacity estimates, +16
the last anchor's SOC (‰, 0xFFFF none), +18 charge counted since it (mAh,
i32); the open interval: +22 charge counted (mAh, i32), +26 running time
(s), +30 discharge (mAh); +34 the RTC time of the save (s since 2000, 0
not known); +38 the last capacity estimate (Ah x 100); 0 to +40; +40 the
save's sequence number (u32; 0 from builds before the second copy);
CRC-32 (IEEE) of bytes 0..44 at +44. Written when a drain or capacity estimate
is taken, when a clean record was taken at start-up (again as not clean,
so a later crash cannot bring back old counts), and before a deliberate
reset (0x1518/0x1519) or a power-off (clean). A start restores the
learned values from any valid record, and the interval and the anchor
only from a clean one at most 1 h old by the RTC. Without a valid record
(or with an older build's EEPROM): drain 50 mA, nothing learned.

## State of health (FC04 0xA050, Rust only)

Read only (`src/soc/soh.rs`, `src/soc/SOH.md`, IMPROVEMENTS.md 11). The SOH
OpenSeplos reports (0x1006, CAN 0x355, the display, BLE, the bank) is the
measured capacity over the rated capacity (cfg+0xB0), moving at most 2 %
down or 1 % up per 30 days by the RTC, within 50-100 %. The capacity it
moves toward:
- with 3 plateau-step results and a `Q_low` (0xA0C0 below): `Q_low` + the
  median of the last 7 `Q_top`s (corrected to 25 °C);
- else with 3 qualified estimates: their median, weighted by the square of
  each estimate's SOC span (the capacity learning's raw estimates, 0xA04B,
  taken with the mean cell temperature within 15-45 °C over the whole span
  between their two anchors);
- else none: the model, 100 % less 20 % per 3000 equivalent full cycles
  (the cycle count 0x1007: discharged Ah / rated Ah, from the discharge
  counter 0x1004) and less the calendar term (0xA0D5).

Readers: `tools/osettings.py --learned`, batlog (`ha_bms.py`: "SOH source",
"Capacity, measured", "SOH capacity estimates"). A read stays within
0xA050..0xA05F. Older builds answer exception 02 (and report C's SOH).

| Register | Content |
|---|---|
| 0xA050 | format (1) |
| 0xA051 | the SOH reported, 0.1 % (as 0x1006) |
| 0xA052 | its source: 0 the model (nothing measured yet: cycles and calendar, 0xA0D4), 1 the anchor estimates (0xA055), 2 the plateau step and the anchors (`Q_low` + `Q_top`, 0xA0C1) |
| 0xA053 | the cycle model's SOH, 0.1 % (cycles only; the model with the calendar term is 0xA0D4) |
| 0xA054 | the measured SOH, 0.1 % (rate limited); 0 not yet |
| 0xA055 | the anchor estimates' capacity: the median of the qualified estimates kept, weighted by their SOC span squared (an estimate stored before the spans were kept counts as 30 %), Ah x 100; 0 none (shown from the first; the SOH uses it from the third) |
| 0xA056 | qualified estimates taken |
| 0xA057 | qualified estimates in the median (0-7) |
| 0xA058 | estimates not qualified (temperature) |
| 0xA059 | the last qualified estimate, Ah x 100; 0 none |
| 0xA05A | the lowest mean cell temperature over its span, 0.1 °C, i16; 0x8000 none |
| 0xA05B | whole days since it; 0xFFFF none (or no RTC time) |
| 0xA05C, 0xA05D, 0xA05E | 0 (reserved). 0xA05C held the equivalent full cycles until they became the cycle count 0x1007: the same number twice. A fraction of a cycle there would add nothing either: 0x1004 (the counter, 10 Ah) and the rated capacity (0x1358, Ah x 100) give the exact quotient |
| 0xA05F | what the start found in the EEPROM: 0 the read failed (nothing saved this run), 1 no record (nothing learned yet: the first start of a build with it), 2 the record, 3 a record for another rated capacity (not used: starts again) |

**The record** (two copies, EEPROM 2384..2432 and 2512..2560, the tails of
history slots 18 and 19, the newer valid one used, `src/storage/copies.rs`;
C never touches them; 48 bytes, little-endian): "SH", version 1, the
estimates kept (0-7); +4 the rated capacity they are relative to (Ah x
100), +6 qualified estimates, +8 not qualified, +10 the measured SOH (‰, 0
not yet), +12 the RTC time it last moved (s since 2000), +16 the RTC time
of the last qualified estimate, +20 that estimate (‰ of rated), +22 its
lowest temperature (0.1 °C, i16), +24 the ring's next slot, +25 0, +26 the
estimates kept (7 x u16, ‰ of rated); 0 to +40; +40 the save's sequence
number, CRC-32 (IEEE) of bytes 0..44 at +44. Read at start-up before the
tasks start; written when an estimate is taken (qualified or not) and when
the measured SOH moves.

## State of health: its parts (FC04 0xA0C0, Rust only)

What the SOH (0xA050) is made of (`soc::soh::Report::part`; method and
evidence in `src/soc/SOH.md`). Read only but for 0xA0DE. A read stays
within 0xA0C0..0xA0EF; older builds answer exception 02. Capacities Ah x
100 (0 none); ‰ of the rated capacity where it says so. Reader:
`tools/osettings.py --learned`; batlog / Home Assistant ("SOH confidence",
"Capacity source", "Capacity target", "Resistance growth", "SOH model",
"Plateau step Q_top").

**The plateau step** (`soc::step`): the charge from a full charge with a CV
tail to the step between the two LFP/graphite discharge plateaus (the
graphite's stage transition, ~67 % SOC), on a discharge at 0.01-0.1C,
15-35 °C, without a recharge of 1 % in between: `Q_top`. Corrected to 25 °C
by 2 ‰ of rated per °C. The capacity below the step, `Q_low`, from an
anchor estimate spanning 50 % or more (its capacity less the median
`Q_top`), before the first one a prior: the capacity in force when the
third `Q_top` came less their median.

| Register | Content |
|---|---|
| 0xA0C0 | format (1) |
| 0xA0C1 | the capacity the SOH moves toward (before the 100 % cap), Ah x 100; 0 none (the model) |
| 0xA0C2 | the median `Q_top` (at 25 °C), Ah x 100 |
| 0xA0C3 | `Q_top`s kept (0-7; the step's capacity from 3) |
| 0xA0C4 | `Q_low` in use, Ah x 100; 0 none |
| 0xA0C5 | `Q_low`'s calibrations behind it (0-5); 0 with 0xA0C4 set: the prior |
| 0xA0C6 | the last `Q_top` as measured, Ah x 100 |
| 0xA0C7 | the same at 25 °C |
| 0xA0C8 | its run's mean cell temperature, 0.1 °C, i16; 0x8000 none |
| 0xA0C9 | its run's mean discharge current, 0.1 A |
| 0xA0CA | whole days since it; 0xFFFF none (or no RTC time) |
| 0xA0CB, 0xA0CC | step runs completed, aborted (kept in the EEPROM) |
| 0xA0CD-0xA0D0 | runs aborted since the start: a recharge (1 % below the deepest point), the temperature (outside 15-35 °C), 72 h, no step by 60 % deep. A run counts from 15 % deep: a recharge before that (the daily case) is not one |
| 0xA0D1 | the run now: 0 none, 1 armed (a full charge with a tail), 2 binning, 3 a step found, waiting for the next bins |
| 0xA0D2 | its depth, ‰ of rated |
| 0xA0D3 | the anchor estimates' weighted median (as 0xA055), Ah x 100 |
| 0xA0D4 | the model SOH, ‰: the cycle model less the calendar term, at least 500 |
| 0xA0D5 | the calendar term, ‰: 20 ‰ x √(effective age / 1 year) |
| 0xA0D6 | the cycle model's loss, ‰ (1000 - 0xA053) |
| 0xA0D7 | the effective age, days at 25 °C and below 60 % SOC (`soc::aging`: hours counted by the RTC, x 0.48 at 5 °C .. x 1.89 at 45 °C, x 1.15 at 60-90 % SOC, x 1.5 above; time while the BMS is off at most 92 days at once; and the days before the first count from 0xA0DE, at 0.84) |
| 0xA0D8 | resistance growth: the average cell's resistance now over its baseline, ‰, the bands' mean weighted by their windows; 0 none |
| 0xA0D9 | the band (0-7, 5 °C each, as 0xA06E) with the most windows among those; 0xFFFF none |
| 0xA0DA, 0xA0DB | that band's resistance now and its baseline, µΩ |
| 0xA0DC | cells whose relative resistance rose since first believed (as 0xA07B: a connection or a cell, not the pack's aging) |
| 0xA0DD | confidence: bits 0-1 the level, 0 the model, 1 measured but stale (the last estimate of the source in use over 180 days ago) or scattered (half the interquartile range of its ring over 3 % of rated), 2 measured, recent and consistent, 3 the step and the anchors both there and within 3 %; bit 4 the step and the anchors more than 5 % apart; bit 5 no step result in 90 days; bit 6 resistance growth 1300 ‰ or more; bit 7 a cell's resistance rising; bit 8 the features record not restored at this start |
| 0xA0DE | R/W: in service since, days since 2000-01-01 (0 not set; 0-36524; at most today, else not taken). Seeds the calendar model with the days before this build's first start. Saved in the features record |
| 0xA0DF | what the start found of the features record: 0 the read failed (nothing saved this run), 1 none, 2 restored, 3 for another rated capacity (not used) |
| 0xA0E0 + k | band k's resistance growth, ‰ (0 none: not Active, no baseline, or fewer than 9 windows since it) |
| 0xA0E8 + k | band k's baseline, µΩ: the resistance in use when the band was first Active (0xA086 + k then); 0 none. Cleared with the learned resistances (0xA00B) |

The resistance per band is `charge::ccl`'s (0xA086 + k): the learner's
median of its last 9 windows, each scaled to the band's centre temperature
(5 % per °C, `outputs::balance_learn`). Growth compares a band with itself
only: the activation energy fitted on the development pack was 33-47 kJ/mol
depending on the range and the window. 1000 ‰ is the pack as OpenSeplos
first learned it, not as new; datasheets end a cell at 150 % of its initial
resistance. Not in the SOH, not on CAN.

**The features record** (two copies, each in two pieces: EEPROM
2640..2688 + 2768..2816 and 2896..2944 + 3024..3072, the tails of history
slots 20-23, the newer valid one used, `src/storage/copies.rs`; 96 bytes,
little-endian): "SF", version 1, 0; +4 the rated capacity (Ah x 100); +6
the `Q_top`s kept (low nibble) and their next slot (high nibble), +7 the
same for `Q_low`; +8 the `Q_top`s (7 x u16, ‰ of rated at 25 °C); +22 the
`Q_low`s (5 x u16, ‰); +32 their anchor estimates' spans (5 x u8, %); +37
the prior `Q_low` (‰, 0 none); +39 the anchor estimates' spans (7 x u8, %,
by the v1 record's ring slots); +46 runs completed, +48 aborted; +50 the
last `Q_top` as measured (‰), +52 its temperature (0.1 °C, i16), +54 its
current (0.1 A), +56 its RTC time (s since 2000); +60 the effective age
counted (milli-hours), +64 the RTC time counted to, +68 in service since,
+70 the first count's day (days since 2000); +72 the resistance baselines
(8 x u16, µΩ); +88 the save's sequence number, +92 CRC-32 (IEEE) of bytes
0..92. Written when a `Q_top` or a `Q_low` is taken, an anchor estimate
qualifies, a baseline is taken or cleared, "in service since" is written,
and once a day for the calendar. A record for another rated capacity is
not used. A pack updated from a build before it keeps its v1 record's
measured SOH; the features start empty.

## Charge current limit (FC04 0xA060, Rust only)

Not in C (exception 2 there; older OpenSeplos builds answer exception 2
too). The CCL DVCC sends and what set it (`src/charge/dvcc.rs`
`ccl_part`, `src/charge/ccl.rs`; design in `src/comms/can/VICTRON_CVL.md`
"Charge limits that allow for the cell's resistance"), written by the CAN
task once a DVCC step; all 0 (word 0 = 0) while DVCC does not run and in a
`c-limits` build. A read stays within 0xA060..0xA0A7. Currents 0.1 A,
0xFFFF = no limit / not in force. Reader: `tools/osettings.py --ccl`;
batlog/Home Assistant.

The curve (codes 5 and 6, 0xA069, 0xA06A) is the backstop since
2026-12-06 (`src/charge/derating.rs` `ChargeCurve`: a C-rate of the
rated capacity cfg+0xB0 by the room below DVCC's cell stop, 1C from 100 mV
below it down, 0.3C at 50 mV, 0.1C at 10 mV, 0 at the stop; on the real
pack 290 A to 3435 mV, 87 A at 3485, 36 A at 3520, 0 at 3535); before,
C's curve (200 A up to 3420 mV, 0 at 3550). Same words, same codes; only
the curve changed.

| Register | Content |
|---|---|
| 0xA060 | format (1) |
| 0xA061 | the CCL sent in 0x351 (after the hard stops) |
| 0xA062 | DVCC's target: the lowest limiter, before its ramp |
| 0xA063 | what binds: 0 the configured current (cfg+0xCC), 1 the taper to the cell OVP, 2 the temperature window, 3 the SOC taper, 4 GX keepalive lost (half), 5 the backstop on the raw voltage, 6 the backstop on the compensated voltage (or 30 mV lower, state-of-power mode), 7 the state-of-power limit, 8 the cold limit, 9 a hard stop (protection, failure, cells-full latch, start-up, stale AFE: CCL 0), 10 the ramp (CCL rising, or held 30 s after a decrease), 11 the top-cell curve: the charge current by the highest cell's distance below the top-cell target (since 2026-12-13) |
| 0xA064-0xA068 | the limiters 0-4 above (configured current, OVP taper, temperature window, SOC taper, GX) |
| 0xA069 | the backstop on the raw highest cell |
| 0xA06A | the backstop on the compensated cells (= 0xA069 when not in force) |
| 0xA06B | the state-of-power limit (0xFFFF not in force) |
| 0xA06C | the cold limit (0xFFFF none: 15 °C or warmer, or off) |
| 0xA06D | in force: 0 the backstop on the raw voltage (mode off, no Active band, a protection), 1 compensated, 2 state of power, 3 both |
| 0xA06E | the temperature band of the cells' mean temperature (0-7: [5k, 5k + 5) °C; 0xFFFF none) |
| 0xA06F, 0xA070 | its resistance in use, low (median - spread: the correction) and high (median + spread: the state of power), µΩ; 0 = none |
| 0xA071 | the cell (1-16) whose compensated voltage sets 0xA06A |
| 0xA072 | the correction taken off that cell, mV (at most 30) |
| 0xA073 | the cell (1-16) whose state-of-power limit is lowest; 0 none |
| 0xA074 | the EKF's V_rc, 0.1 mV, i16 |
| 0xA075 | the polarization still to come at this current (R1·I - V_rc), 0.1 mV, i16 |
| 0xA076 | band states, 2 bits per band (band k at bit 2k): 0 learning, 1 active, 2 rejected |
| 0xA077, 0xA078 | band reasons, 4 bits per band (bands 0-3, 4-7): 1 out of range, 2 inconsistent windows, 4 changed fast (the old value held), 8 above the next colder band |
| 0xA079, 0xA07A | cell states, 2 bits per cell (cells 1-8, 9-16) |
| 0xA07B-0xA07E | cell reasons, 4 bits per cell (4 cells per word): 1 relative resistance out of range (beyond half the average cell's), 8 resistance rising since first believed (diagnostic: a loosening connection; no limit changes) |
| 0xA07F | anomalies: bit 0 a band rejected, bit 1 a cell rejected, bit 2 a cell's resistance rising, bit 3 a band changed fast |
| 0xA080-0xA083 | resistance windows dropped since the start: paused (failure, protection, stale AFE, current reading lost, zero not calibrated), a cell bled, the current only followed time, out of the believed range |
| 0xA084, 0xA085 | the IR mode and cold mode set (0xA009, 0xA00A) |
| 0xA086 + k | band k's resistance in use, µΩ (the learner's median, or the old value while a jump holds); 0 none |
| 0xA08E + c | cell c's relative resistance when first believed (the baseline for "rising"), µΩ, i16; 0x8000 none |
| 0xA0A0 + k | band k's spread (half the interquartile range of its kept windows), µΩ; 0 not known |

## Balancing learned per pack (FC04 0xA100, Rust only)

Report-only (`src/outputs/balance_learn.rs`; balancing does not use it
yet). Kept twice in the EEPROM (the tails of history slots 1-4 and
12-15, a trailer each in slots 16 and 17; `src/storage/copies.rs`), restored at
start-up. Reader: `tools/osettings.py --learned`. A read stays within
0xA100..0xA15F; 0x8000 in an i16 field means not known. 0xA108..0xA10A
and 0xA150.. (the average cell's resistance) came on 2026-11-28; older
builds answer 0xA108..0xA10A with 0 and 0xA150 with exception 02.

| Register | Content |
|---|---|
| 0xA100 | format (1) |
| 0xA101 | cells |
| 0xA102 | resistance windows used (600 s on the plateau, at least 20 A of swing) |
| 0xA103 | knee charges seen |
| 0xA104 | charge pairs that gave a balance current |
| 0xA105 | balance current, mA (0 = not known yet) |
| 0xA106, 0xA107 | last knee charge, RTC seconds since 2000 (u32, high word first; 0 = none) |
| 0xA108 | windows that gave the average cell's resistance |
| 0xA109 | the last of them: the average cell's resistance (absolute: the cell and its share of the connections; slope of the cell sum against current with a time trend, 600 s on the plateau, current not just a ramp), µΩ; 0 = none yet |
| 0xA10A | that window's mean cell temperature (rt+0x12), 0.1 °C, i16 |
| 0xA10B-0xA10F | 0 |
| 0xA110 + c | cell c's relative resistance (cell and connections minus the cells' average), µΩ, i16 |
| 0xA120 + c | cell c's lag in the last knee charge: mAh charged after the first cell crossed 3450 mV (IR-compensated) until it did; 0xFFFF = did not cross |
| 0xA130 + c | cell c's bleed minutes since the last knee charge |
| 0xA140 + c | cell c's relative leakage, µA, i16 (+ = loses charge faster than the average) |
| 0xA150 + k | the average cell's resistance in temperature band k (k < 8: [5k, 5k + 5) °C, band 0 also below, band 7 also above): the median of its last 9 windows, µΩ; 0 = not known. Cell c's is this plus 0xA110 + c |
| 0xA158 + k | windows band k has seen (saturating at 255) |

## Firmware log and crash record (FC04 0x8000 / 0x9000, Rust only)

Not in C (it answers these with exception 2). `src/platform/debug_log.rs`,
`src/platform/crash.rs`, reader `tools/rust_log.py`.

| Registers | Content |
|---|---|
| 0x8000-0x8031 (50) | header: format (1), bytes written (u32), ring size, starts (u32), RCC_CSR at this start (u32), build id (8 ASCII, raw order), crash record: kind (0 none, 1 panic, 2 HardFault, 3 unhandled IRQ), start no., pc, lr, xpsr, cfsr, hfsr, bfar, mmfar, line, irqn (u32 each, high word first), file (32 bytes, raw order) |
| 0x9000 + w (w < 2048), count <= 100 | log ring bytes from offset 2w, raw memory order: rzcobs defmt frames, decoded with `defmt-print -e <ELF of that build>` |

The ring (4 KB) and the record sit in RAM that neither the startup code
nor the Seplos bootloader clears, so after a crash or a watchdog reset they
show what happened. In safe mode (`src/platform/boot.rs`) only RS485-1 runs, and these
registers, 0x1518 and 0x1519 still answer.

The build id is the git commit (7 characters, "+" for a tree with changes,
`build.rs`); the version it belongs to is at 0xA00C (the header has no
spare word). The tools show both: "OpenSeplos 2.0.0 (build a2ccc70)".

## UART4 shared: the PC tools and a bank (Rust only)

RS485 #1 (UART4) is one bus for the PC tools (BMS-Studio, UpdateBMS,
batlog) and, in a bank, every pack (`src/comms/modbus/bus.rs`, `task.rs`).

**Baud** (0xA008, `src/storage/settings.rs`): 19200 as C, or 115200
(BMS-Studio works at it; APB1 24 MHz gives BRR 208, +0.16 %). Read before
UART4 opens, in force from the next start; every pack on one bus needs the
same. **Safe mode always runs 19200** (it does not read the setting), so a
wrong setting cannot lock the PC out of a pack in trouble. The ways back
to 19200: safe mode, and the Seplos bootloader, fixed at 19200 (its 1 s window at every
start, `fwupdate.py --catch`). UpdateBMS talks 19200 only: it updates a
pack at 115200 only through the bootloader's window.

**Address:**
- Bank mode off: rt+0x70, as C (0 for a single pack). Unchanged.
- Bank mode running: the pack's bank address 1-16 (0xA011, claimed by the
  bank node), and **no reply at all** before the claim or with no address
  free (0xFE). Packs answering 0 at once would collide, and 0 is Modbus's
  broadcast address. So in bank mode a frame for address 0 is neither
  answered nor acted on (no broadcast 0x1519 sends a whole bank into the
  bootloader), nor is a frame for another pack. `osettings.py --scan`
  lists the packs (FC04 0xA010 at 1-16).
- BLE keeps rt+0x70 (one phone, one pack); safe mode, which runs no bank,
  answers rt+0x70 (0) at 19200.

**Updating a pack in a bank:** FC10 0x1519 to its bank address. UpdateBMS
and `fwupdate.py` send it to 0, which bank mode ignores: until
`fwupdate.py` takes an address, send 0x1518 (reset) to the bank address
and catch the bootloader's window (`fwupdate.py --catch`; at 19200, the
bootloader's baud, whatever 0xA008 says).
The other packs see 0x1519 / 0x1518 to any address and the bootloader's
frames (or, at 115200, the noise they make) and keep their bank frames off
the bus while that lasts (`bus::update_in_progress`, 20 s after the last
sign).

**Hushing a bank:** FC10 0x1518 = 0x0000 to address 0, at the bank's baud,
keeps every pack's bank frames off the bus for 20 s and does nothing else
(bank mode ignores address 0; a single pack answers a wrong 0x1518 value
with exception 03, which is not sent). Before talking at 19200 to a pack in
safe mode or a bootloader on a bus whose bank runs at 115200, where the
bank cannot read that traffic as an update.

**The bus watch** (`bus.rs`), what the bank's RS485 link reads before it
sends; `now` is `embassy_time::Instant` in ms as u32:

| Interface | Meaning |
|---|---|
| `bus::since_external_ms(now)` | since the last piece on UART4 that was not a bank burst: a Modbus frame to or from any address, a bootloader frame, noise, a UART error |
| `bus::transaction_open(now)` | a Modbus request was seen and the addressed pack's reply not yet, for at most `REPLY_WINDOW_MS` (120); none for a broadcast |
| `bus::update_in_progress(now)` | FC10 0x1518 / 0x1519 to any address, a bootloader frame ("::::", UpdateBMS's ASCII restart "~2600…\r"), then any unreadable traffic, until `UPDATE_HOLD_MS` (20 000) after the last. Noise alone is no update, except for a pack that has heard nothing readable since its start and gets 3 unreadable pieces within 500 ms (it restarted during an update at 115200 and hears the bootloader's 19200 bytes only as errors). With the bank's link on UART4 (`share::share_uart4`): a pack that has not sent yet and hears other packs reply to the PC but no bank burst `SILENT_BANK_MS` (2 500) after its first readable piece, within 20 s of it, holds until the first bank burst (it started during a hold whose signs it did not hear) |
| `bus::reply_pending()` | this pack owes a reply (until its last stop bit) |
| `bus::unreadable_alarm()` | only unreadable traffic for 5 minutes (`UNREADABLE_ALARM_MS`, pauses under a minute): the wrong baud, most likely. `update_in_progress` is true meanwhile (quiet is the safe side); 0xA025 bit 4 |
| `bus::share::receiving()` | bytes are coming in on UART4 right now |
| `bus::share::share_uart4(burst_len)` | the bank's link runs on UART4: before the UART4 Modbus task starts. The task then cuts every chunk into pieces (`bus::next_piece`: a Modbus frame by its length and CRC, a bank burst by `burst_len`), hands bank pieces and UART errors to `bus::share::BANK_RX`, and shares its send half in `bus::share::UART4_TX` |

**Reply latency** (emulator, release build, batlog-like polling, 180 s of
guest time per run; request end to the first reply byte, the 4 ms reply
delay included; the emulator delivers a request at once, so add its wire
time on a real bus):

| | p50 | p99 | max | history (FC04 0x1600) |
|---|---|---|---|---|
| before (main cf2d67c), 19200 | 5.9 ms | 11.7 ms | 12.8 ms | 54-63 ms |
| with the bus watch, 19200 | 5.9 ms | 11.7 ms | 12.6 ms | 46-63 ms |
| with the bus watch, 115200 | 5.9 ms | 11.3 ms | 11.6 ms | 45-67 ms |

The rest is the executor (one thread, `crate::shared`): another task's
synchronous step delays the wake-up by up to ~9 ms. History reads wait for
the persist task's EEPROM bus. In bank mode a read reply that cannot start
within `REPLY_DEADLINE_MS` (90) of the request is dropped and the PC asks
again, so the other packs' bank links need wait no longer than
`REPLY_WINDOW_MS`; a write's reply (a flash save takes ~0.1 s before it)
always goes. The 60 s port line in the log has the longest reply time and
the replies dropped as late.

**Tools:** `osettings.py`, `rust_log.py`: `--baud 115200`, `--addr N`;
batlog: `BMS_BAUD`, `BMS_ADDR` as a list (`1-4`, `1,2,5`; Home Assistant
follows the first); `app_parity.py --rust-baud 115200`.

## Bootloader update (FC04 / FC10 0xB000, Rust only)

Not in C. The running firmware writes the Rust bootloader's inactive slot
(design: `bootloader/DESIGN.md`; layout, formats and stage 0's rules: the
`bootimage` crate): a slot file (`tools/osbl/osbl.py build`: `slot_a.bin`,
`slot_b.bin`, the bootloader linked at its slot's base, the slot header at
0x40, a 32-byte trailer) goes into a 10 KB RAM staging buffer, is checked,
and is written to the slot stage 0 does not start, the commit record last.
Code `src/platform/bl_update/`, the task `src/platform/bl_update_task.rs`,
the tool `tools/blupdate.py`. RS485-1 reaches it at either baud (and
RS485-2); BLE, read-only, only reads its status.

Flash below the application (`bootimage::layout`): pages 0-3 the Seplos
bootloader, the boot window and stage 0 (never written here), 4-8 slot A
(0x08002000), 9-13 slot B (0x08004800), 14 and 15 their record pages
(0x08007000, 0x08007800: commit record, trial and confirm marks, pack log).

**Status, FC04 0xB000-0xB029** (u32 high word first):

| Register | Content |
|---|---|
| 0xB000 | channel version (1) |
| 0xB001 | state: 0 idle, 1 unlocked, 2 receiving, 3 staged (complete and checked), 4 writing, 5 done (stage 0 starts it at the next start), 6 failed (the old slot stays) |
| 0xB002 | the last refusal or failure (`channel::Error`): 1 wrong state, 2 bad key, 3 bad size, 4 out of order, 5 past the size, 6 bad chunk, 7 file CRC32, 8 trailer, 9 slot header, 10 board, 11 MCU, 12 linked for the slot stage 0 starts, 13 stack pointer, 14 reset vector, 15 another vector, 16 stage 0's own check, 17 the slot stage 0 starts has not confirmed a start (restart first), 18 commit CRC32, 19 preconditions, 20 the slots changed since staging, 21 session timeout, 22 aborted, 23 erase, 24 program, 25 verify, 26 pack-log entry, 27 commit record, 28 stage 0 would not start it, 29 address guard |
| 0xB003 | preconditions failing at the last check (bits below) |
| 0xB004-05 | announced size, bytes |
| 0xB006-07 | announced CRC32 |
| 0xB008-09 | bytes received |
| 0xB00A | the slot stage 0 starts: 0 none, 1 A, 2 B |
| 0xB00B | the target (`slot::install_target`): 0 none yet, 1 A, 2 B |
| 0xB00C | write phase: 1 erase record page, 2 erase slot, 3 program, 4 verify, 5 pack-log entry, 6 commit record, 7 check |
| 0xB00D-0E | bytes programmed |
| 0xB00F-10 | the flash address of a write error, or the offset of a refused chunk |
| 0xB011 | preconditions failing now |
| 0xB012-13 | DBGMCU_IDCODE as read at start (the board: 0x21040418; a genuine F105: 0) |
| 0xB014-15 | CPUID as read at start (the board: 0x410FC241) |
| 0xB016-17 | the target's sequence number |
| 0xB018 | staging buffer bytes; 0xB019 data bytes per chunk at most (240); 0xB01A 1 with the stage-0 install built in (the installer image); 0xB01B the flash size register (KB); 0xB01C 1 when stage 0 is in the boot path (0: no slot runs; a slot written is the install's staging, always A) |
| 0xB01D | the Rust bootloader's hand-over as read at this start (BKP DR40, `bootimage::bkp::handoff`): 0xB0xx, bits 0-1 the slot (0 A, 1 B), bit 2 the boot window, bit 3 after a download, bit 4 the slot on its trial; 0 = not started by the Rust bootloader (`tools/install_openseplos.py` checks it) |
| 0xB01E | unconfirmed starts as the bootloader counted them at this start (BKP DR42) |
| 0xB020-24 | slot A as stage 0 sees it: flags (bit 0 usable, 1 tried, 2 confirmed, bits 8-15 `SlotFault` + 1: 1 no commit, 2 record for the other slot, 3 CRC, 4 header, 5 vectors, 6 failed its trial), sequence (u32), version (u32) |
| 0xB025-29 | slot B, the same |

Preconditions (bits of 0xB003 / 0xB011, `precond.rs`): 0 safe mode, 1
power-off requested (0x1517, rt+0x6A bit0, the power-off flag), 2 pack
switched off or its shutdown flags set, 3 a Modbus reset pending, 4 lowest
cell below max(cell low alarm, cell UV protection + 100 mV), 5 pack below
max(pack low alarm, pack UV protection + 100 mV per cell), 6 UV protection,
any failure (rt+0x69) or the AFE fault latched, 7 start-up window not over,
8 an update on the shared bus (`bus::update_in_progress`), 9 the power hold
(PE9) not driven high, 10 the task watchdog not feeding, 11 the update task
not running (safe mode, or not started yet).

**Commands, FC10** (exception 04 when the channel refuses: 0xB002 says
why; 02 for another register or count):

| Register | Count | Content |
|---|---|---|
| 0xB040 | 2 | unlock: 0x424C 0x5550 ("BLUP"); starts a session (in any state but writing) |
| 0xB042 | 4 | announce: the file's size and CRC32 (u32 each), once a session |
| 0xB050 | 2-121 | a chunk: its byte offset, then up to 240 bytes in raw order. The offset must be the next byte expected; the last chunk taken, repeated (a lost reply), is answered again and changes nothing. The last byte runs the checks: CRC32, trailer (kind, length, CRC32), slot header, linked for the slot stage 0 does not start, board, MCU (`bootimage::mcu_ok`: DEV_ID 0x418 or IDCODE 0 on a Cortex-M3, 256 KB, Cortex-M3/M4), vector table, then `slot::check` on exactly what will be in flash; and the slot stage 0 starts must have confirmed a start |
| 0xB060 | 2 | commit: the CRC32 again; every precondition met; the slots unchanged since staging. The update task then writes |
| 0xB062 | 1 | abort: 0xAB07 (not while writing) |

A session ends after 30 s without a command. The write (`channel.rs`,
`bl_update_task.rs`): erase the target's record page, erase its five pages,
program the file page by page (each read back), the first pack-log entry
(0 standalone, the bank address, or 0xFE in bank mode without one), the
commit record last (read back), then stage 0's choice must be the target;
preconditions checked and the IWDG fed before every step; an erase or page
tried three times. A power cut or reset at any point leaves the old slot
or, once the commit record is complete, the new one. Trial and confirm
marks are left to stage 0 and the new bootloader.

**FC04 0xC000-0xEFFF**: the flash of 0x08002000-0x08007FFF (pages 4-15),
register `0xC000 + (address - 0x08002000) / 2`, raw byte order, at most
125 registers.

### The stage-0 install (the installer image only)

Only in the installer image (`--features stage0-install`; 0xB01A = 1):
the one-time install of stage 0 next to the Seplos bootloader, from a stock
Seplos bootloader or the boot-window one (`bootimage::install`,
`src/platform/bl_update/stage0_glue.rs`, `bootloader/DESIGN.md` "The
zero-erase install"); `tools/install_openseplos.py` (or `blupdate.py
install`) drives it. Slot A must be written first (with no stage 0 in the
boot path the channel above always targets A).

| Register | Count | Content |
|---|---|---|
| FC10 0xB070 | 2 | unlock: 0x5330 0x494E ("S0IN"); only while the slot channel is idle, done or failed |
| FC10 0xB072 | 4 | stage 0's size and CRC32 (u32 each) |
| FC10 0xB074 | 2-121 | a chunk: its byte offset, then the bytes (in order) |
| FC10 0xB076 | 2 | commit: the CRC32 again; the flash is checked, the preconditions too, and the install runs at once (exception 04 on a refusal: 0xB031 says why) |
| FC04 0xB030 | 1-9 | state (0 idle, 1 unlocked, 2 receiving, 3 staged, 4 installed, 5 failed); error (1 stage 0's size, 2 not a Seplos bootloader the install knows, 3 the gap, window or stage-0 area holds something else, 4 slot A not usable or slot B in use, 5 the marker word, 6 the record's place, 7 not this firmware's stage 0, 8 a program failed; 0x20 wrong state, 0x21 CRC, 0x22 chunk order, 0x23 preconditions); size (u32); received (u32); the steps done in flash (bit 0 the code, 1 the window's `bcc`, 2 its `pop`, 3 the application record, 4 the marker switched, 5 stock: the data zeroed, 6 stock: the loop branch zeroed; all: 0x1F boot window, 0x7F stock); programs made; 0xB038 the Seplos bootloader found: 0 unknown (the install refuses it), 1 the boot-window one, 2 stock |

## Clone flash probe (FC04 / FC10 0xB080, Rust only)

Only in builds with `--features flash-probe` (it ran on the development pack
2026-12-02; out of normal builds for flash); without it 0xB080-0xB0BE
answer as any other unused address. Not in C. The checks `bootloader/DESIGN.md` ("Before any hardware step")
asks of the development pack's MCU, on the scratch page 0x0803C800-0x0803CFFF
(the last application page before the marker), on command only:
`src/platform/flash_probe.rs`, run by the bootloader update task; the tool
`tools/flashprobe.py`. Refused when the running image reaches the page,
under the same preconditions as a slot write (0xB011); its own address
guard (that page only); the page is left erased.

| Register | | Content |
|---|---|---|
| FC10 0xB080 | 2 | unlock: 0x5052 0x4F42 ("PROB"), 30 s to start |
| FC10 0xB082 | 1 | start: 0x5354; exception 04 when refused |
| FC04 0xB090 | 1 | state: 0 idle, 1 unlocked, 2 requested, 3 running, 4 done, 5 failed |
| 0xB091 | 1 | error: 1 bad key, 2 wrong state, 3 preconditions (bits in 0xB092), 4 the running image reaches the page (its end in 0xB093-94), 5 the page not erased at the end, 6 unlock timed out, 7 the slot channel is writing |
| 0xB095 | 1 | the last check done (1-8) |
| 0xB096-0xB0B3 | 6 x 5 | the operations (erase; 0xA55A into erased flash; 0x0000 over it; 0x1234 into erased flash; 0x4321 over it; erase again): time in µs (u32), FLASH_SR and FLASH_CR right after it, the value read back (an erase: the first offset not 0xFFFF, or 0xFFFF) |
| 0xB0B4-0xB0BA | 7 | SysTick COUNTFLAG with PRIMASK set: flags seen (of 2), poll loops to the first (u32) and between (u32), registers restored, CSR before |
| 0xB0BB | 1 | BKP DR1 at this start (the probe's marker 0x50B1 if it survived) |
| 0xB0BC-BD | 2 | RCC_CSR at this start |
| 0xB0BE | 1 | DR1 read back after the probe wrote the marker |

## Error Codes

| Code | Meaning |
|------|---------|
| 0x01 | Illegal function (feature not enabled; Rust: any write over BLE, which is read-only) |
| 0x02 | Illegal data address (wrong register count or unsupported register) |
| 0x03 | Illegal data value (wrong magic value or calibration failed; Rust: also a config write refused by the range check, 0x1300 above) |
| 0x04 | Refused by the bootloader update channel (Rust only; its 0xB002 says why), or a config/calibration write in safe mode (Rust only: 0x1300, 0x1400, 0x1700, 0x1800, 0x150D-0x150F, 0x151B; the config pages are not loaded there) |
| 0x06 | Device busy (config locked, runtime+0xDC bit3; Rust only: a bank system-block write while the last one still waits for the CAN task) |

C sends **no reply at all** instead of exception 03 (V1.5D 0x08010CC6 on
USART2, 0x08013CBC on UART4); Rust does the same on the RS485 ports
(`task.rs`).

## The display on RS485-2 (slave 0xE0)

The development pack's LCD (config+0xDC bit1 "LCD display" set) is a Modbus master
on RS485-2 (USART2, 19200). Sampled from C's USART2 Modbus context
(0x2000073D) on 2026-11-25 for 90 s (`tools/c_rombl/lcdpoll.py`): one
request about every 100 ms, a fixed cycle of ~0.42 s, all answered by C
without an exception:

| # | Request | Content |
|---|---|---|
| 1 | FC01 0x1200, 144 coils | status, alarm and protection bits (runtime+0x58..) |
| 2 | FC10 0x151C, 1 register = 0x55AA | aerosol contact level 0 over the bus (see above) |
| 3 | FC04 0x1000, 18 registers | pack telemetry |
| 4 | FC04 0x1100, 26 registers | cell voltages and temperatures |

The pack has "Aerosol detection" on, normally-disconnected mode
(config+0xDC = 0x63), so the aerosol input comes from this display's
writes; without them the level expires after 2 s and counts as inactive
(no alarm, no protection either). Rust: the same handler on USART2
(`modbus_task` with `fixed_addr = Some(DISPLAY_BUS_ADDR)`), host test
`handler::tests::lcd_polling_cycle`.

