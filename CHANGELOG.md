# Changelog

The firmware's version is the `openseplos` package version in `Cargo.toml`
(README, "Releases"). The OpenSeplos bootloader has its own version
(`bootloader/Cargo.toml`); each entry names the one released with it.

## Unreleased

**Firmware.**
- The state of health is the measured capacity over the rated capacity
  (`src/IMPROVEMENTS.md` 11): the median of the last 7 capacity estimates
  taken between 15 and 45 °C, moving at most 2 % down or 1 % up a month.
  Until three such estimates exist, a cycle model: 20 % lost in 3000
  equivalent full cycles. It replaces C's 0.1 % per 10 cycles wherever the
  SOH goes (Modbus 0x1006, CAN 0x355, the display, BLE, the bank).
- The cycle count is equivalent full cycles: discharged Ah / rated Ah,
  whole cycles, at most 65000; Seplos counts 1.25 x that, a cycle per 80 %
  of the rated capacity discharged (`src/IMPROVEMENTS.md` 11). It goes
  wherever the cycle count goes (Modbus 0x1007, BMS-Studio "Cycle times";
  the system block 0x2000/0x2100; the display and BLE) and drives the SOH's
  cycle model: one number, computed once. A pack updated from 2.0.0 shows
  fewer cycles (the development pack: 179 instead of 224); the discharge
  counter (0x1004) it comes from is unchanged.
- New read-only registers at Modbus FC04 0xA050: the SOH's source, the
  measured capacity, the qualified estimates
  (`src/comms/modbus/REGISTERS.md`, "State of health"). A new two-copy
  EEPROM record keeps them (history slots 18 and 19); a pack updated from
  2.0.0 starts with the cycle model.

**Tools.** `osettings.py --learned` shows the state of health; batlog
reads 0xA050 and publishes "SOH source", "Capacity, measured" and "SOH
capacity estimates" to Home Assistant ("Cycles" is the equivalent full
cycles now; a development build's "Equivalent full cycles" sensor is
removed).
`cargo soc-replay` reports every capacity estimate with its temperature
and the SOH it gives (`--discharged-ah`, `--gap-s`).

## 2.0.0

The first public release. Firmware 2.0.0, OpenSeplos bootloader 1.1.0.
For the Seplos BMS 3.0 48200 board (hardware V11) only.

**Firmware.** A Rust (`no_std`, Embassy) reimplementation of the Seplos C
firmware V1.43l, with behavioral parity as the first goal: the same
protections and alarms, MOSFET control, balancing, Modbus registers
(BMS-Studio, the LCD bus, BLE) and inverter CAN protocols (the C protocol
table; Pylon and Victron frames). Deliberate differences are documented
(`src/IMPROVEMENTS.md`); the main ones:

- Dynamic charge limits for the inverter (DVCC: CVL with absorption and
  float, a charge current limit from cell voltage, temperature and a
  learned cell resistance; `src/comms/can/VICTRON_CVL.md`). The C
  firmware's limits remain available as the `c-limits` build.
- An EKF state of charge with a learned standby drain and capacity, and a
  report-only balancing and resistance learner.
- A periodic full-charge request to the inverter (default every 15 days).
- Bank mode: an optional pack-to-pack protocol for packs in parallel, on
  RS485 (default) or CAN (`bank-can` build); off by default, and tested in
  simulation and the emulator only (`src/bank/DESIGN.md`).
- Robustness: a working watchdog, a crash record and log readable over
  Modbus (`tools/rust_log.py`), safe mode after three failed starts, range
  checks on config writes, two copies of the small EEPROM records, BLE
  limited to reads (FC01, FC04).
- The version is reported in full: "OpenSeplos 2.0.0" in the boot log, as
  the Victron connection information (CAN 0x383/0x384) and at Modbus FC04
  0xA00C (major, minor, patch, flags); major and minor in 0x35F and in the
  serial's prefix (Modbus 0x1700).

**Bootloader 1.1.0.** A small A/B bootloader in Rust that installs next to
the Seplos bootloader without erasing it: two slots with a fallback, a
commit record per slot, end-to-end image checks (trailer), confirmation of
a new slot by the application. Bootloader updates go through the running
firmware (`tools/blupdate.py`); application updates keep the Seplos
protocol (UpdateBMS, `fake_updater.py`).

**Installer.** `openseplos-installer-2.0.0.zip` moves a pack from the
Seplos firmware and bootloader to OpenSeplos and its bootloader over
RS485, resumable, with a configuration backup (`install_openseplos.py`;
tested in the emulator; it knows two Seplos bootloader builds and refuses
any other).

**Tools.** Settings (`osettings.py`), log reader, battery logger with Home
Assistant integration (`tools/batlog/`), a board emulator (`emulator/`),
replays of recorded data and a bank simulator.

**Known limits.** One development pack of field experience (16S LiFePO4,
Victron GX on CAN). Not for the 48100 board (current scaling). See
`TODO.md` for the open points.
