# Changelog

The firmware's version is the `openseplos` package version in `Cargo.toml`
(README, "Releases"). The OpenSeplos bootloader has its own version
(`bootloader/Cargo.toml`); each entry names the one released with it.

## 2.4.0

Firmware 2.4.0, OpenSeplos bootloader 1.1.0 (unchanged). Four builds, one
per board: `48200-v11`, `48200-v10`, `48100-v11` and `48100-v10`.

- **The pack no longer switches itself off while an inverter is
  connected.** Seplos's standby time (48 h without charge or discharge,
  "Stand-by sleep") now counts only while no inverter's CAN keepalive
  arrives. A pack left at minimum SOC in winter, with the GX connected,
  switched off after 48 hours and needed its button. Under-voltage and
  failures still switch the pack off as before (IMPROVEMENTS.md 54).
- The log says when the pack hears the inverter ("CAN: inverter
  connected (keepalive), the standby time waits"), and Modbus 0xA02A shows
  it (bit 0 connected, bit 1 heard since the start; `osettings.py`).

## 2.3.0

Firmware 2.3.0, OpenSeplos bootloader 1.1.0 (unchanged). Four builds, one
per board: `48200-v11`, `48200-v10`, `48100-v11` and `48100-v10`.

- **The Victron connection information is "OpenSeplos" and the build**,
  the first 5 characters of the git commit ("OpenSeplos ab351"), no longer
  the version: a build between two releases carried the last release's
  version there. The GX's Firmware version field keeps major and minor
  (v2.2); the full version stays in the boot log, Modbus 0xA00C, the tools
  and Home Assistant.
- The release workflow also refuses a version that is not above the
  release before it, or that has no CHANGELOG.md section.
- **The charge current follows the highest cell near the top**, with
  dbus-serialbattery's default curve measured from the top-cell target: 25 %
  of the configured current 50 mV below it, 5 % 25 mV below, 0.5 % at it. On
  a full-charge request a cell ran from 3.48 to 3.53 V
  in 80 s at 60 A and the charge ended on a cell stop, unbalanced, with the
  SOC at 99 %. Modbus 0xA063 code 11, "top-cell curve" in the tools and Home
  Assistant.
- **The SOC rises to 99.9 % without a full sync** (was 99.0 %), so the last
  percent of a charge shows; 100 % still needs the sync. The GX gets whole
  percent (99).
- Batlog publishes its availability again after an MQTT reconnect (Home
  Assistant showed the pack unavailable until a restart).
- New guides for owners: connecting to a Victron GX
  ([`docs/victron-gx.md`](docs/victron-gx.md)), how the state of charge is
  estimated ([`docs/soc.md`](docs/soc.md)) and how the cells are balanced
  ([`docs/balancing.md`](docs/balancing.md)).

## 2.2.2

Firmware 2.2.2, OpenSeplos bootloader 1.1.0 (unchanged). Four builds, one
per board: `48200-v11`, `48200-v10`, `48100-v11` and `48100-v10`.

- **The 48100 V10 has its own build** (`board-48100-v10`,
  `openseplos-2.2.2-48100-v10.ehex`, `openseplos-installer-2.2.2-48100-v10.zip`),
  and the 48100 V11's is `48100-v11` (`board-48100-v11`; 2.2.1's single
  `48100` build). They differ only in the gain used without a calibration
  page: 6250 on the V10 (Seplos's V1.18b V10 default), 10000 on the V11.
  With the factory page both read the board true; without it the
  48100-v11 build reads a 48100 V10 1.6x (`emulator/ci/board_fixtures.py`,
  the lost-page runs).
- The version flags (Modbus 0xA00F): bit 1 a V10 board's build, bit 2 a
  48100 build; both the 48100-v10. A 2.2.1 48100 build shows as 48100-v11.

## 2.2.1

Firmware 2.2.1, OpenSeplos bootloader 1.1.0 (unchanged). The builds, their
files and the tools are named after the board, the same everywhere; the
firmware's behavior is 2.2.0's.

- **Names.** Three builds: `48200-v11`, `48200-v10` and `48100` (the
  48100 V10 and V11 alike). The cargo features are `board-48200-v11` (also
  the build without a board feature), `board-48200-v10` (was `v10`) and
  `board-48100`. Every release file carries its board:
  `openseplos-2.2.1-48200-v11.ehex`, `-48200-v10.ehex`, `-48100.ehex`,
  `openseplos-installer-2.2.1-<board>.zip`; the variants are
  `-48200-v11-bank-can` and `-48200-v11-c-limits`. In 2.2.0 the 48200 V11
  files had no suffix and the 48200 V10's were `-v10`, which read as any
  V10, the 48100 V10 included.
- The boot log and the tools name the board after the version
  ("OpenSeplos 2.2.1 48200-v11"; a 2.0-2.1 build shows as 48200-v11, which
  it is).
- `install_openseplos.py` stops when the pack runs OpenSeplos for another
  board than the installer pack's; `--change-board` replaces a wrong build
  on purpose.
- The board files name their build (`openseplos_build`) and the gain the
  firmware uses without a calibration page (`default_current_gain`); the
  48100 build reads both 48100 files and checks they agree.

## 2.2.0

Firmware 2.2.0, OpenSeplos bootloader 1.1.0 (unchanged). Three builds, one
per board: the 48200 V11 (the default), the 48200 V10 (`-v10`) and the 48100
(`-48100`), each with its installer pack. Only the 48200 V11 build has run
on a real pack; the 48200 V10 and the 48100 builds have run in the emulator
only.

**Firmware.**
- The SOC holds at 99 % until the pack is shown full (the full anchor or
  the cells-full latch): a count that drifted high over days without a
  full charge reached 100 % with the cells below the knee (`src/IMPROVEMENTS.md` 53). After a full charge the SOC does
  not rise again until the next one. The charge limits do not change.
- The full anchor (the SOC's sync to 100 %, the capacity and drain
  learning, the plateau step) follows the absorption voltage: 50 mV below
  it per cell, within 3.375-3.45 V. It was a fixed 3.45 V, which with
  Seplos's factory config (absorption 3.45 V) the mean cell seldom held,
  so such a pack could stay at 99 %. The factory config now gives 3.40 V;
  a pack with a 3.50 V absorption (cell high-voltage alarm 3.55 V) keeps
  3.45 V (`src/IMPROVEMENTS.md` 53).
- A build for the 48200 V10 board (made before October 2023; 8 shunts
  beside the terminals): `--features v10` reads the current as Seplos's V10
  builds do (raw x gain / 10000, default gain 23800; `src/board.rs`). The
  default build is for the V11; on a V10 it reads the current 2x. Releases
  carry `openseplos-<version>-v10.ehex` and `openseplos-installer-<version>-v10.zip`.
  Modbus 0xA00F bit 1 tells a V10 build, and the boot log names the board.
- A build for the 48100 (100 A) board, V10 and V11 alike (`--features
  board-48100`; the gain is the board's calibration, as Seplos's single
  48100 build): the current raw x gain / 10000, CCL, DCL and the configured
  charge and discharge request at most 100 A, the top of C's charge curve
  100 A, the cell filter's C-rate of 100 A, the gain calibration (0x150E)
  at 30-70 A within 20 A and its gain within 5000-20000, the factory
  config's capacities 100 / 100 / 50 Ah and current coefficient 6. Releases
  carry `openseplos-<version>-48100.ehex` and
  `openseplos-installer-<version>-48100.zip`; Modbus 0xA00F bit 2 tells a
  48100 build.
- The board's numbers come from `boards/<board>.json` at build time
  (`build.rs`, `src/board.rs`), the files the emulator's `--board` reads.

**Emulator.**
- Board files (`boards/*.json`, a JSON Schema) for the 48100 and 48200, V10
  and V11: the current sense, the factory calibration, the rated and the
  charge current. The firmware build takes its board constants from them
  (`build.rs`: the current divisor, the default gain, the charge current
  for CCL, the configured charge request and C's curve, the rated current
  for DCL, the discharge request and the cell filter), and so does
  `seplos_emu.py --board`, which also stops a run whose CAN 0x351 asks for
  more than the board or the config allows (`--board-limits`).
  `emulator/ci/board_fixtures.py` checks the current each firmware reads and
  the limits it sends on each board; the integration run shows the matrix
  in its job summary. Seplos's own 48100 builds send the configured
  discharge request as DCL unclamped (180 A on a 100 A board).

## 2.1.0

Firmware 2.1.0, OpenSeplos bootloader 1.1.0 (unchanged). The update image
is for a pack that runs OpenSeplos; a pack on the Seplos firmware starts
with the installer pack.

**Firmware.**
- The state of health is the measured capacity over the rated capacity
  (`src/IMPROVEMENTS.md` 11): the median of the last 7 capacity estimates
  taken between 15 and 45 °C, moving at most 2 % down or 1 % up a month.
  Until three such estimates exist, a cycle model: 20 % lost in 3000
  equivalent full cycles. It replaces Seplos's 0.1 % per 10 cycles wherever the
  SOH goes (Modbus 0x1006, CAN 0x355, the display, BLE, the bank).
- The cycle count is equivalent full cycles: discharged Ah / rated Ah,
  whole cycles, at most 65000; Seplos counts 1.25 x that, a cycle per 80 %
  of the rated capacity discharged (`src/IMPROVEMENTS.md` 11). It goes
  wherever the cycle count goes (Modbus 0x1007, BMS-Studio "Cycle times";
  the system block 0x2000/0x2100; the display and BLE) and drives the SOH's
  cycle model: one number, computed once. A pack updated from 2.0.0 shows
  fewer cycles (a 290 Ah pack: 179 instead of 224); the discharge
  counter (0x1004) it comes from is unchanged.
- New read-only registers at Modbus FC04 0xA050: the SOH's source, the
  measured capacity, the qualified estimates
  (`src/comms/modbus/REGISTERS.md`, "State of health"). A new two-copy
  EEPROM record keeps them (history slots 18 and 19); a pack updated from
  2.0.0 starts with the cycle model.
- The state of health measures the capacity a second way, from the
  plateau step (`src/soc/SOH.md`, `src/IMPROVEMENTS.md` 11): the charge
  from a full charge with a CV tail to the step between the two discharge
  plateaus (`Q_top`, corrected to 25 °C) plus the charge below it (`Q_low`,
  calibrated by capacity estimates spanning 50 % or more). With three step
  results the SOH moves toward `Q_low` + the median `Q_top`; the capacity
  estimates' median is weighted by their SOC span squared. Until something
  is measured the model has a calendar term too: 2 % x √(effective age in
  years), the age counted by the RTC, faster warm and full. The SOH still
  goes wherever it went, within 50-100 %, at most 2 % down or 1 % up a
  month.
- Resistance growth per 5 °C band: the balancing learner's average-cell
  resistance now over its value when the charge limit first believed the
  band (the baseline; cleared by 0xA00B), and their mean, flagged at 130 %.
  Reported apart, never in the SOH. The learner scales each window to its
  band's centre temperature (5 % per °C) before the band's median: the
  charge limit's input moves with it (`src/charge/CCL_TESTPLAN.md`,
  "2026-12-07": -0.4 % of the charge allowed over 300 h of batlog, no limit
  exceeded).
- New registers at Modbus FC04 0xA0C0 (0x30 words): the capacity the SOH
  moves toward, `Q_top`, `Q_low`, the step runs, the model and its parts,
  the resistance growth per band and its baselines, a confidence word;
  0xA0DE (FC10) sets "in service since" for the calendar model
  (`src/comms/modbus/REGISTERS.md`, "State of health: its parts"). 0xA052
  gains the source 2 (the plateau step). A new two-copy EEPROM record keeps
  the new state (history slots 20-23); a pack updated from a build before
  it keeps its measured SOH and starts the step empty.
- A current reading offset toward discharge no longer turns the charge
  side's over-voltage protection off (`src/IMPROVEMENTS.md` 48): a
  discharge current releases the cell (pack) OV protection only below its
  threshold, the protection forces the charge MOSFET off in the
  discharging state too, and the charge MOSFET stays off in the start-up
  window. Seplos's logic: a charge read as a discharge went on into the
  cells past the protection.
- A frozen cell reading is a failure, "break line" (`src/IMPROVEMENTS.md`
  49): a raw reading that does not move by a mV while the cells' median
  moves 20 mV, or while 3 % of the rated capacity flows one way. Both
  MOSFETs open, CCL and DCL 0, the GX shows an internal failure; it clears
  when the reading moves. Switched by the "break line" failure switch (on
  in Seplos's defaults).
- No charging below 0 °C (`src/IMPROVEMENTS.md` 50): the charge low
  temperature protection sets below 0 °C whatever its configured value
  (Seplos's configs: -10 °C) and switch, and releases above 2 °C (or the
  configured release, if higher).
- With "Under SOC protect" on, DVCC's DCL reaches 0 1 % above the SOC low
  protection, tapering from 4 % above that, so an inverter that follows DCL
  stops before the protection opens the discharge MOSFET
  (`src/IMPROVEMENTS.md` 51; `src/comms/can/VICTRON_CVL.md`).
- The SOC low alarm and protection wait for the first SOC estimate; without
  a capacity record they tripped in the start-up window
  (`src/IMPROVEMENTS.md` 52).
- Bank mode on RS485: a pack that starts while the bank is paused for an
  update it did not see (the update failed, so no bootloader traffic
  follows) waits until the bank talks again, instead of becoming a second
  master. It waits when, for 2.5 s, it hears other packs answer the PC but
  no bank traffic; at most 40 s (`src/bank/DESIGN.md`; bank simulator
  `--rs485 115200 --pc`, seed 108). A single pack is not affected.
- The bank code logs warnings and errors only; claims and role changes
  show in the bank status (Modbus 0xA010).
- Release builds use opt-level "z" with LLVM's machine outliner off: the
  image is about 11 KB smaller (the default image 192,464 of 217,088 bytes of the app
  area). The behaviour is unchanged (host tests, the emulator's boot and
  fault scenarios, the pack simulator).

**Tools.** `osettings.py --learned` shows the state of health and its
parts (0xA0C0); `osettings.py --in-service YYYY-MM-DD` sets the service
date. batlog reads 0xA050 and 0xA0C0 and publishes "SOH source" (the
model, the anchor estimates or the plateau step), "Capacity, measured",
"SOH capacity estimates", "SOH confidence", "Capacity target", "Plateau
step Q_top", "Resistance growth" and "SOH model" to Home Assistant
("Cycles" is the equivalent full cycles now; a development build's
"Equivalent full cycles" sensor is removed).
`cargo soc-replay` reports every capacity estimate with its temperature
and the SOH it gives (`--discharged-ah`, `--gap-s`), every plateau-step
run, the rings, the fused capacity and a fit of `Q_top` on temperature and
current (`--step-mv`, `--step-debug`, `--drop-gap-estimates`).
`cargo pack-sim`: the findings F1-F5 are fixed and checked as invariants
(`pack_ov_cut`, `pack_uv_cut`, `stuck_reading_cut`, `soc_before_estimate`;
`forced_off_cuts`, `cell_ov_cut`, `temperature_cut` and `dvcc_bounds`
tightened); a `pack_thresholds` scenario reaches the pack OV and UV
protections (every protection now fires in 2000 seeds). The emulator's
fault scenarios add `offset_charge`, `stuck_cell` and `cold_charge`, with
the probe's faults `fg_offset:N` and `afe_stuck:K`
(`emulator/ci/fault_battery.json`).
The firmware update tool is `emulator/bridge/fwupdate.py` (was
`fake_updater.py`; same options). CI actions run on Node 24.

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

**Known limits.** One pack of field experience (16S LiFePO4,
Victron GX on CAN). Not for the 48100 board (current scaling). See
`TODO.md` for the open points.
