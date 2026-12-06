# Changelog

The firmware's version is the `openseplos` package version in `Cargo.toml`
(README, "Releases"). The OpenSeplos bootloader has its own version
(`bootloader/Cargo.toml`); each entry names the one released with it.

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
