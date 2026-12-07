# Known issues and deliberate differences

This file lists the problems found in the Seplos firmware while porting
it, the problems found in OpenSeplos's own code, and the places where
OpenSeplos behaves differently from the Seplos firmware on purpose. Each
entry says what Seplos does, what OpenSeplos does, and what is still open.

**The Seplos firmware.** Seplos's original firmware is written in C.
OpenSeplos reimplements version V1.43l of it (the 48200 application image
`48200_APP_V1.43l`, dated 2025-04-19), reverse-engineered from the binary.
Some entries also describe the later V1.5D (2025-11-18). Below, "Seplos"
means that original firmware. Its binary has no symbol names, so its
functions are named here by what they do, e.g. Seplos: `ocv_to_soc()`; the
table at the end gives each name's address in V1.43l.

Entry numbers are stable: code comments and other documents cite them
("IMPROVEMENTS.md 34"). A new entry gets the next free number; entries are
never renumbered or reused.

**Status**
- **Fixed**: OpenSeplos no longer has the problem.
- **Partly fixed**: the main risk is handled; what is left is under "Still open".
- **Open**: the problem is still there in OpenSeplos.
- **Deliberate difference**: OpenSeplos does something else than Seplos on
  purpose. Seplos's behavior is not exactly a bug, but OpenSeplos's is
  better for the pack or the user.
- **Replaced**: Seplos code that OpenSeplos does not run. The entry records
  what Seplos does; OpenSeplos's own replacement does not have the problem.

**Origin**: *Seplos* if the problem is in the Seplos firmware; *OpenSeplos*
if it was found in OpenSeplos's own code (there is no Seplos code for it,
or the port got it wrong).

**Each entry**: a status line; **What Seplos does** (for an OpenSeplos
origin: **What happened**); **What OpenSeplos does**; where something is
left, **Still open**; and a reference line with the code (`Code:`) and the
Seplos functions (`Seplos:`, with their addresses in the table at the end).

**Terms**: "the pack" is the battery with this BMS; "the inverter" is what
the pack talks to on CAN (a Victron GX, a Pylon-compatible inverter). CVL,
CCL and DCL are the charge voltage limit, the charge current limit and the
discharge current limit the pack sends to the inverter. DVCC is OpenSeplos's
own way to compute them (`comms/can/VICTRON_CVL.md`); the `c-limits` build
sends Seplos's values instead. Setting names in quotes are the names
BMS-Studio shows. Code paths are under `src/`; Seplos functions are
V1.43l's unless marked V1.5D.

## Index

| # | Title | Area | Origin | Status |
|---|---|---|---|---|
| [1](#1-li-ion-ocv-table-has-a-wrong-entry) | Li-ion OCV table has a wrong entry | SOC (Seplos) | Seplos | Replaced |
| [2](#2-ocv-interpolation-overflows) | OCV interpolation overflows | SOC (Seplos) | Seplos | Replaced |
| [3](#3-coulomb-counter-skips-a-step-at-a-boundary) | Coulomb counter skips a step at a boundary | SOC (Seplos) | Seplos | Replaced |
| [4](#4-no-rest-period-before-the-voltage-recalibration) | No rest period before the voltage recalibration | SOC (Seplos) | Seplos | Replaced |
| [5](#5-lifepo4-plateau-makes-the-voltage-recalibration-imprecise) | LiFePO4 plateau makes the voltage recalibration imprecise | SOC (Seplos) | Seplos | Replaced |
| [6](#6-voltage-drift-correction-pulls-the-soc-down) | Voltage drift correction pulls the SOC down | SOC (Seplos) | Seplos | Replaced |
| [7](#7-idle-soc-floor-is-too-aggressive) | Idle SOC floor is too aggressive | SOC (Seplos) | Seplos | Replaced |
| [8](#8-no-current-offset-calibration-in-the-count) | No current offset calibration in the count | SOC (Seplos) | Seplos | Replaced |
| [9](#9-integer-truncation-adds-up-in-the-count) | Integer truncation adds up in the count | SOC (Seplos) | Seplos | Replaced |
| [10](#10-undocumented-charge-rate-factor) | Undocumented charge rate factor | SOC (Seplos) | Seplos | Replaced |
| [11](#11-crude-linear-aging-model) | Crude linear aging model (cycles, SOH) | SOC | Seplos | Fixed |
| [12](#12-faults-overwrite-the-soc) | Faults overwrite the SOC | SOC (Seplos) | Seplos | Replaced |
| [13](#13-fixed-depth-dual-moving-average) | Fixed-depth dual moving average | SOC (Seplos) | Seplos | Replaced |
| [14](#14-fragile-capacity-learning) | Fragile capacity learning | SOC (Seplos) | Seplos | Replaced |
| [15](#15-no-working-watchdog) | No working watchdog | Robustness | Seplos | Fixed |
| [16](#16-hardware-watchdog-was-the-aerosol-input) | "Hardware watchdog" was the aerosol input | Protection | OpenSeplos | Fixed |
| [17](#17-cell-voltage-step-limiter-shared-counter-and-overflow) | Cell voltage step limiter: shared counter and overflow | Cell measurement | Seplos | Fixed |
| [18](#18-rejected-config-writes-are-still-saved-and-applied) | Rejected config writes are still saved and applied | Config writes | Seplos | Fixed |
| [19](#19-a-new-charge-voltage-reaches-can-only-after-a-restart) | A new charge voltage reaches CAN only after a restart | Inverter CAN | Seplos | Fixed |
| [20](#20-a-corrupt-cell-or-sensor-count-hangs-the-firmware) | A corrupt cell or sensor count hangs the firmware | Alarms | Seplos | Fixed |
| [21](#21-the-soc-forced-full-flag-is-never-set) | The "SOC forced full" flag is never set | Alarms | Seplos | Deliberate difference |
| [22](#22-more-than-four-temperature-sensors-stop-the-pack) | More than four temperature sensors stop the pack | Temperature | Seplos | Fixed |
| [23](#23-current-temperature-compensation-uses-the-absolute-temperature) | Current temperature compensation uses the absolute temperature | Current measurement | Seplos | Fixed |
| [24](#24-pack-current-shown-1-a-low-while-charging-through-the-limiter) | Pack current shown 1 A low while charging through the limiter | Current measurement | Seplos | Deliberate difference |
| [25](#25-the-protocol-list-names-25-inverters-two-protocols-run) | The protocol list names 25 inverters; two protocols run | Inverter protocol | Seplos | Deliberate difference |
| [26](#26-the-soc-count-reads-high-by-the-standby-drain) | The SOC count reads high by the standby drain | SOC estimator | OpenSeplos | Fixed |
| [27](#27-the-socs-hysteresis-never-built-up) | The SOC's hysteresis never built up | SOC estimator | OpenSeplos | Fixed |
| [28](#28-no-range-check-on-config-writes) | No range check on config writes | Config writes | Seplos | Fixed |
| [29](#29-a-temperature-sensor-count-of-0-silences-the-temperature-protection) | A temperature sensor count of 0 silences the temperature protection | Temperature | Seplos | Fixed |
| [30](#30-the-small-eeprom-records-had-one-copy) | The small EEPROM records had one copy | Storage | OpenSeplos | Fixed |
| [31](#31-another-bmss-frame-counted-as-the-inverters-keepalive) | Another BMS's frame counted as the inverter's keepalive | Inverter CAN | OpenSeplos | Fixed |
| [32](#32-anyone-in-ble-range-could-write-everything) | Anyone in BLE range could write everything | BLE | Seplos | Fixed |
| [33](#33-repeated-calibrations-drift-without-end) | Repeated calibrations drift without end | Calibration | Seplos | Fixed |
| [34](#34-every-config-save-erased-the-flash-pages) | Every config save erased the flash pages | Config storage | Seplos | Fixed |
| [35](#35-a-failed-current-read-kept-the-last-current) | A failed current read kept the last current | Current measurement | Seplos | Fixed |
| [36](#36-a-short-circuit-while-charging-was-closed-into-again) | A short circuit while charging was closed into again | Protection | Seplos | Fixed |
| [37](#37-a-failure-froze-the-pack-state-failures-did-not-stop-the-ccl) | A failure froze the pack state; failures did not stop the CCL | Protection | Seplos | Fixed |
| [38](#38-tasks-caught-up-after-a-stall) | Tasks caught up after a stall | Robustness | OpenSeplos | Fixed |
| [39](#39-the-heater-had-no-over-temperature-interlock) | The heater had no over-temperature interlock | Heater | Seplos | Fixed |
| [40](#40-bank-pack-to-pack-frames-are-not-authenticated) | Bank: pack-to-pack frames are not authenticated | Bank | OpenSeplos | Partly fixed |
| [41](#41-bank-a-follower-does-not-protect-itself-without-a-master) | Bank: a follower does not protect itself without a master | Bank | OpenSeplos | Open |
| [42](#42-fixed-charge-curve-not-scaled-to-the-pack) | Fixed charge curve, not scaled to the pack | Charge limit | Seplos | Fixed |
| [43](#43-the-charge-limit-ignores-the-cells-resistance) | The charge limit ignores the cells' resistance | Charge limit | Seplos | Fixed |
| [44](#44-nothing-held-the-limits-to-the-boards-rating) | Nothing held the limits to the board's rating | Charge limit | OpenSeplos | Fixed |
| [45](#45-external-switch-off-at-power-on-closed-the-mosfets) | External switch off at power-on closed the MOSFETs | Power | Seplos | Fixed |
| [46](#46-inverter-can-silent-for-5-s-after-a-start) | Inverter CAN silent for 5 s after a start | Inverter CAN | Seplos | Deliberate difference |
| [47](#47-the-auto-forced-output-switch-cannot-be-set) | The "Auto forced output" switch cannot be set | Power | Seplos | Open |

## Seplos's state of charge code (entries 1-14)

OpenSeplos does not run Seplos's SOC code. Its SOC is its own estimator
(`soc/ekf.rs`, run by `soc/system.rs`) with capacity learning
(`soc/capacity.rs`) and a learned standby drain (`soc/learn.rs`). Entries
1-10 and 12-14 describe Seplos's coulomb counter, voltage recalibration, filters
and capacity learning, as a record of what Seplos does; an earlier port of that
code was removed. Only the cycle count is Seplos's (entry 11).

### 1. Li-ion OCV table has a wrong entry
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** Entry 16 of the Li-ion voltage-to-SOC table
is 4943 mV, far above any Li-ion cell (about 4.2 V at most). The table is
no longer rising (3842 → 4943 → 4053 mV), so a cell between 3842 and
4053 mV jumps from 70 % to about 90 % SOC.

**What OpenSeplos does.** It does not use this table. The fix would be
about 3950 mV.

Seplos: `ocv_table_li_ion` (data; the entry at +32)

### 2. OCV interpolation overflows
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** The interpolation between two table points
cuts the product to 16 bits before it divides. On the LiFePO4 plateau
(SOC 29.7 % to 61.4 % over 16 mV) the product passes 65535 and the result
is wrong.

**What OpenSeplos does.** It does not use this code. The fix would be
32-bit arithmetic.

Seplos: `ocv_to_soc()`

### 3. Coulomb counter skips a step at a boundary
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** When the charge counted equals exactly minus
one step, the SOC step down is skipped (a `!=` test instead of `<=`). Rare,
but each time it leaves 0.1 % of SOC behind.

**What OpenSeplos does.** It does not use this code.

Seplos: `coulomb_counter_update()`

### 4. No rest period before the voltage recalibration
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** It sets the SOC from the cell voltage as soon
as the pack goes idle. Cells need 30-60 minutes of rest (LiFePO4 longer)
before their voltage shows the SOC; right after a charge or discharge the
result is biased in that direction.

**What OpenSeplos does.** The estimator weighs the rest voltage against the
count, and corrects from it only after a rest, with the hysteresis and the
cell's polarization taken off.

Seplos: `calibrate_soc_from_voltage()`

### 5. LiFePO4 plateau makes the voltage recalibration imprecise
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** On the LiFePO4 table, 3308-3348 mV covers SOC
29.7 % to 99.3 %: 40 mV for 70 % of the SOC. Small noise or a temperature
change moves the SOC a lot when Seplos recalibrates from the voltage.

**What OpenSeplos does.** The estimator relies on the count on the plateau
and takes corrections mainly where the voltage curve is steep.

Seplos: `ocv_table_lifepo4` (data)

### 6. Voltage drift correction pulls the SOC down
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** It nudges the SOC by 0.1 % towards the
voltage, after about 10 minutes to go down but 20 minutes to go up. Over
time the SOC drifts low, which gives early low-battery warnings.

**What OpenSeplos does.** It does not use this code.

Seplos: `soc_voltage_drift_correction()`

### 7. Idle SOC floor is too aggressive
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** After about one hour idle above the
chemistry's voltage threshold, the SOC is raised to at least 20 %.
Self-discharge takes weeks, not hours, and a LiFePO4 cell at 3.3 V can
hold far more or far less than 20 %.

**What OpenSeplos does.** It does not use this code.

Seplos: `coulomb_counter_update()`

### 8. No current offset calibration in the count
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** The count assumes the current sensor reads 0
with no current. Any offset counts as charge or discharge all the time.

**What OpenSeplos does.** The current has Seplos's zero-current calibration
(Modbus 0x150D, now bounded: entry 33). The estimator also learns its
count's error from one full charge to the next as a standby drain
(entry 26), whatever its cause.

Seplos: `coulomb_counter_update()`

### 9. Integer truncation adds up in the count
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** The count uses 16- and 32-bit integers and
divides with truncation. Over thousands of steps the lost fractions bias
the SOC.

**What OpenSeplos does.** The count goes into the SOC in exact fixed-point
steps (entry 26).

Seplos: `coulomb_counter_update()`

### 10. Undocumented charge rate factor
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** A fixed lookup scales the counted current by
the current (a kind of charge efficiency). It is not documented and cannot
be set; at high currents it may count too little, at low currents too
much.

**What OpenSeplos does.** It counts charge with a fixed efficiency (0.998)
and discharge without one.

Seplos: `coulomb_counter_update()`, `current_to_charge_rate_lookup()`

### 11. Crude linear aging model
**Status:** Fixed · **Area:** SOC · **Origin:** Seplos

**What Seplos does.** The cycle count is 1.25 × the total
discharge ("Total discharge capacity") ÷ the rated capacity, and the SOH is
100 % minus 0.1 % per 10 cycles. The SOH is a count of the discharge only:
it never looks at what the pack holds. It is linear (no "knee" near 80 %),
does not depend on temperature, has no calendar aging, and it reaches 80 %
after 1600 full cycles, below any LFP datasheet. The 1.25 most likely
counts a cycle per 80 % of the rated capacity discharged.

**What OpenSeplos does.** The SOH is the pack's measured capacity over its
rated capacity:
- The measured capacity is the median of the last 7 qualified capacity
  estimates. An estimate is the charge between two SOC anchors at least
  30 % apart (a full charge, a rest low on the voltage curve: entry 14).
  It qualifies when the mean cell temperature stayed between 15 and 45 °C
  over its whole span: in the cold an LFP cell measures low (higher
  resistance, slower relaxation; datasheets give 93-95 % of the capacity
  at 10 °C, 97-99 % at 15 °C). The median ignores up to three bad
  estimates of seven.
- The SOH moves toward that median by at most 2 % down or 1 % up per 30
  days (by the RTC), and stays within 50-100 %.
- Until three qualified estimates exist (a new pack, a pack that rarely
  rests at low SOC, a cold one), the SOH comes from a cycle model: 100 %
  less 20 % per 3000 equivalent full cycles (discharged Ah ÷ rated Ah),
  the low end of LFP cycle ratings. At the third estimate the SOH switches
  to the median and is rate limited from then on.
- The SOH goes where Seplos's went (BMS-Studio, CAN 0x355, the display, BLE,
  the bank). The source, the measured capacity and the estimates are at
  Modbus FC04 0xA050 (`tools/osettings.py --learned`, Home Assistant). The
  learned state is kept in the EEPROM (two
  copies); a pack with no record starts with the cycle model.
- The cycle count ("Cycle times" in BMS-Studio, the display, BLE) is
  equivalent full cycles: discharged Ah ÷ rated Ah, whole cycles, at most
  65000. Cell datasheets rate cycle life in full cycles, so the number
  compares with them directly. One function gives both the reported count
  and the cycle model's input. The development pack shows 179 cycles where
  Seplos showed 224.
- Nothing else uses the SOH: the protection, the charge limits and the SOC
  do not change. The SOC estimator still counts with the moving average of
  all estimates (entry 14).

On the development pack (290 Ah, about two years old; recordings July to
December 2026) the capacity learning took 4 estimates, all between 17.6 and
29.6 °C: 222.6, 299.6, 298.1 and 306.0 Ah. Two of them span recording gaps
of 7 days and 16 hours, which the firmware would not have. The two clean
ones say 103 % of rated; with fewer than three, the cycle model reports
98.8 % (181 full cycles). Since November the pack sits at 12-15 °C and
rarely below 50 % SOC: no estimate was taken in that time.

**Still open.**
- A pack that never rests low and full on the same cycle, or stays below
  15 °C, keeps the cycle model or the SOH it has.
- Over a restart the temperature span counts from the start: the part
  before it is not known.
- The model has no calendar aging and no knee.

Code: `soc/soh.rs` (SOH, cycle count), `soc/system.rs` · Seplos: `update_cycles_and_soh()`

### 12. Faults overwrite the SOC
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** An over-current fault sets the SOC to 0 % and
an over-voltage fault sets it to 100 %. The battery is neither empty nor
full then; the count is lost and needs a voltage recalibration to recover.

**What OpenSeplos does.** Faults do not change the SOC (see also entry 21).

Seplos: `soc_fault_adjustment()`

### 13. Fixed-depth dual moving average
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** A two-stage filter (40 × 5 = 200 samples)
with a fixed depth, no reset after a fault, a jump when the first stage
wraps for the first time, and 90 bytes of buffers.

**What OpenSeplos does.** It does not use this filter.

Seplos: `adc_dual_moving_average()`

### 14. Fragile capacity learning
**Status:** Replaced · **Area:** SOC (Seplos) · **Origin:** Seplos

**What Seplos does.** It learns the capacity only from full
charges, detects "full" through an NTC resistance value, forces the SOC to
fixed values (98 %, 100 %), and does not bound the result: one bad event
can spoil the capacity.

**What OpenSeplos does.** `soc/capacity.rs` learns from the charge between
two SOC anchors at least 30 % apart (a full charge, or a rest on a steep
part of the voltage curve), takes only estimates within 50-110 % of the
rated capacity, and averages them. The SOH takes the estimates
themselves, with a temperature check and a median (entry 11).

Seplos: `soc_capacity_learning()`

## Entries 15-47

### 15. No working watchdog
**Status:** Fixed · **Area:** Robustness · **Origin:** Seplos

**What Seplos does.** V1.43l never starts a watchdog. It carries a
window-watchdog scheme (refresh only while an alive flag is set, or while
flash is written), but nothing enables that watchdog or sets the flag: it
is dead code. If the firmware hangs, the MCU stays stuck, the MOSFETs keep
their last state, and there is no protection until a power cycle. The AFE
does not take over (Seplos sets it so it does not switch the MOSFETs). The fault
handlers (HardFault and the like) also loop forever with the MOSFETs as
they were.

**What OpenSeplos does.** The independent watchdog (about 4 s) starts at
the top of `main`. It is fed only while the tasks the protection depends
on (AFE, current sense, ADC, the 100 ms pass, SOC, the 1 ms task, CAN) all
check in at least once per 2 s. A crash (panic, HardFault) switches the
outputs off and resets at once. After 3 failed starts in a row (none
reached 60 s with every task checking in) the pack starts in safe mode:
outputs off, Modbus on RS485 #1 only.

Trade-off: a reset briefly leaves the outputs undriven, so the MOSFETs may
switch off, which Seplos never does. A stuck protection loop is worse.

Code: `platform/watchdog.rs`, `platform/boot.rs`, `platform/crash.rs` · Seplos: `wwdg_irq_handler()` (the unused watchdog interrupt); the fault handlers `hard_fault_handler()`, `mem_manage_handler()`, `bus_fault_handler()`, `usage_fault_handler()`, `nmi_handler()`

### 16. "Hardware watchdog" was the aerosol input
**Status:** Fixed · **Area:** Protection · **Origin:** OpenSeplos

**What Seplos does.** The input the early port called a "hardware
watchdog" is the aerosol (fire suppression) contact: the "Aerosol detection
function" switch turns it on, "Aerosol normally disconnected mode" sets its
polarity, and with "LCD display" set its level comes over Modbus (0x151C)
instead of the pin. It sets and clears the "Aerosol" failure without
latching, and acts only through the normal MOSFET fault masks.

**What OpenSeplos does.** The early port invented a latching emergency
shutdown branch for it and never ran the input. Now `aerosol.rs` follows Seplos
exactly and runs every protection pass; the invented branch is gone.

Code: `protection/aerosol.rs` · Seplos: `failure_checks()` (its aerosol part, at the end)

### 17. Cell voltage step limiter: shared counter and overflow
**Status:** Fixed · **Area:** Cell measurement · **Origin:** Seplos

**What Seplos does.** After the first 20 samples, Seplos limits how far
each reported cell voltage may move per 100 ms: fast in the direction the
current pushes, slow against it, and in 1 mV steps below 1 mV per pass.
Two bugs:
- The counter for those 1 mV steps is one byte shared by all 16 cells. A
  cell that is still rising clears it, so while charging a falling cell
  may not move at all.
- The table interpolation cuts a product to 16 bits. Between 200 and 300 A
  the fast step is far too small (250 A gives 361.8 mV instead of 375 mV),
  and above 300 A it reads the constants after the table.

**What OpenSeplos does.** One counter per cell, 32-bit products, and the
last table row from 300 A on. This only changes how fast the reported cell
voltage follows. The protections read these values, so they now see a cell
moving against the current at the intended rate.

Code: `measure/cell_filter.rs` · Seplos: `cell_voltage_chain()`; the step limit `cell_step_limits()`, `cell_step_table` (data)

### 18. Rejected config writes are still saved and applied
**Status:** Fixed · **Area:** Config writes · **Origin:** Seplos

**What Seplos does.** When a Modbus write runs past the end of its
block, Seplos answers exception 02 but has already copied the words that fit.
It then clamps, saves the flash page and applies the config anyway (the
identity page too). The tool is told "rejected" while the BMS changed.

**What OpenSeplos does.** Exception 02 changes nothing; RAM and flash stay
as they were. The reply bytes are the same as Seplos's.

Code: `comms/modbus/handler.rs` (`rejected_or`) · Seplos: `modbus_write_config()` (0x1300), `modbus_write_switches()` (0x1400), `modbus_write_identity()` (0x1700)

### 19. A new charge voltage reaches CAN only after a restart
**Status:** Fixed · **Area:** Inverter CAN · **Origin:** Seplos

**What Seplos does.** The CVL that Seplos sends (Pylon, and Victron in
the `c-limits` build) comes from a working copy of the "charge request
voltage" setting, made at start-up only. A charge voltage written from
BMS-Studio is saved but not sent until the next restart.

**What OpenSeplos does.** When a write changes the charge request voltage,
the working copy takes it at once. Only then: Seplos also puts a pack-voltage
snapshot in that copy when the cells are full, and that is not
overwritten. DVCC (the default for Victron) computes its own CVL and is
not affected.

Code: `config/runtime.rs` (`Runtime::set_config`) · Seplos: `system_init()` (the start-up copy), `build_can_limits_frame()` (the CAN frame)

### 20. A corrupt cell or sensor count hangs the firmware
**Status:** Fixed · **Area:** Alarms · **Origin:** Seplos

**What Seplos does.** The per-cell and per-sensor alarm loops
count with a byte against the 16-bit number of cells and number of
temperature sensors. A count of 256 or more (a corrupt config) never ends
the loop: the main loop stops and the firmware hangs (it has no working
watchdog, entry 15). With a watchdog, the pack would reset again and
again.

**What OpenSeplos does.** The loops stop at 16 cells and 8 sensors. For
counts up to 255 the result is the same as Seplos's.

Code: `alarms/voltage.rs` (`cell_alarms`), `alarms/temperature.rs` (`sensor_maps`) · Seplos: `cell_voltage_alarms()` (cells), `charge_temperature_checks()` (sensors)

### 21. The "SOC forced full" flag is never set
**Status:** Deliberate difference · **Area:** Alarms · **Origin:** Seplos

**What Seplos does.** Seplos's coulomb counter sets a "SOC forced full"
flag when an over-voltage protection appears, and forces the SOC to 100 %.
With the "Intermittent charge" switch on, the SOC protection then releases
a latched over-voltage protection once the SOC falls below "Power supply
SOC". The flag also resets the high-voltage latches.

**What OpenSeplos does.** Its SOC estimator does not jump to 100 %, so it
does not set the flag either. Without the jump, an SOC below "Power supply
SOC" would release the over-voltage protection at once, and the voltage
alarm would set it again on the next pass. The cell over-voltage
protection still releases below "Cell over voltage recovery" and on a
discharge current, as in Seplos.

Code: `alarms/current.rs` (module docs) · Seplos: `coulomb_counter_update()` (sets the flag), `soc_alarm_protection()` (the release)

### 22. More than four temperature sensors stop the pack
**Status:** Fixed · **Area:** Temperature · **Origin:** Seplos

**What Seplos does.** The board has four cell temperature inputs.
BMS-Studio allows a temperature sensor count up to 8, and Seplos accepts it.
Sensors 5-8 then read 0 K (-273 °C): the charge and discharge
under-temperature protections switch both MOSFETs off, and after 5 s the
NTC failure is raised. The pack stops for a configuration mistake.

**What OpenSeplos does.** The sensor count is limited to the board's four
inputs, at start-up and after every config write, so a written 5-8 reads
back as 4 and the pack keeps running. As with Seplos's other limits, the flash
page keeps the written value until its next save; every start limits it
again.

Code: `config/apply.rs`, `measure/temp_filter.rs` (`CELL_NTCS`); test `alarms::tests::five_sensors_configured_do_not_stop_the_pack` · Seplos: `process_adc_readings()` (ADC), `temperature_average()` (filter), `apply_config_changes()` (limits)

### 23. Current temperature compensation uses the absolute temperature
**Status:** Fixed · **Area:** Current measurement · **Origin:** Seplos

**What Seplos does.** With the "Current detector temperature
compensation" switch on (off in the factory defaults), Seplos lowers the current
by a factor that grows with the absolute power-board temperature (about
2.3 % at 25 °C and 5 % at 60 °C with the default "Current detector
correction factor" 8). It fades in only while the board is more than 5 K
above ambient with more than 3 A. So a board calibrated with the switch
off reads 2-3 % low at room temperature once it is switched on, and a
shunt that is warm from a warm cabinet gets no correction.

**What OpenSeplos does.** The usual model of a drifting shunt: the current
is corrected by `1 + tc × (T - 25 °C)`, with T the power-board temperature
(the sensor next to the MOSFETs and the shunt) and tc the correction
factor, now read as ppm/K. The correction is limited to ±10 %, and none is
applied while the power sensor is out of range (as Seplos). The same switch
turns it on, still off by default. The stored factor 8 now means almost
nothing (0.03 % at 60 °C); Seplos's slope with 8 is about 783 ppm/K.

**Still open.** No board has a measured coefficient yet. Measure the
board's drift before switching it on (`TODO.md`, "Current temperature
coefficient").

Code: `measure/current.rs` (`temp_comp_ppm`, `calibrate_current`), `measure/fuel_gauge_task.rs` · Seplos: `current_temp_correction()` (correction term), `current_sense_read()` (applied)

### 24. Pack current shown 1 A low while charging through the limiter
**Status:** Deliberate difference · **Area:** Current measurement · **Origin:** Seplos

**What Seplos does.** While charging runs through the current
limiter (limiter MOSFET on, charge MOSFET off), Seplos reports the pack current
1 A lower than measured when the filtered current is about 11.5-12.5 A
(with hysteresis, 11-13 A). The filtered currents themselves are not
shifted. This corrects no known error and protects nothing; it only
changes what BMS-Studio, the display and Seplos's RS485 inverter protocol show.

**What OpenSeplos does.** The pack current is the filtered current as
measured (while charging or discharging; else 0, as Seplos). In OpenSeplos the
pack current also feeds the SOC estimator, which would count the shift. If
the limiter circuit really made the shunt read 1 A high, the SOC would need
that correction too; no measurement shows it.

Code: `measure/current.rs` (`CurrentFilter`) · Seplos: `filter_current()`, `limiter_current_shift()`

### 25. The protocol list names 25 inverters; two protocols run
**Status:** Deliberate difference · **Area:** Inverter protocol · **Origin:** Seplos

**What Seplos does.** Seplos reports its 25 protocol table entries over
Modbus 0x1800 (BMS-Studio) and, one by one, to the LCD's protocol menu:
each an inverter model and a protocol name.

**What OpenSeplos does.** It runs two protocols: Victron CAN for entry 5
and Pylon CAN for every other entry, the RS485 entries included (it has no
RS485 inverter protocol). Each block now says what runs ("Pylon CAN 1.2" or
"Victron CAN 3.85"), and the LCD's list is entries 0-5 (1-4 "runs as
Pylon"). The entry numbers stay Seplos's everywhere: the LCD loads its list only
at its own power-up and keeps writing the old numbers, BMS-Studio's
dropdown has its own table with Seplos's numbers, and Seplos reads the same config
page after a downgrade. The block format, the query and the end marker are
Seplos's.

Code: `comms/modbus/pcs.rs` · Seplos: V1.5D `protocol_table` (data), `protocol_scheduler()` (query), `modbus_read_handler()` (0x1800 read)

### 26. The SOC count reads high by the standby drain
**Status:** Fixed · **Area:** SOC estimator · **Origin:** OpenSeplos

**What happened.** The estimator counted only the measured pack current.
That current is 0 at rest (the 0.4 A dead band), and the BMS's own supply
never passes the shunt. So from one full charge to the next the count came
out high: on the development pack by about 1.0-1.4 Ah a day, about 0.4 %
of SOC a day. The first full charge under OpenSeplos found the SOC at 100 %
while 3.3 % more went in. Also, each 200 ms step was rounded to the
precision of the floating-point SOC (a 50 mA step was lost), and the 0.998
charge efficiency was also applied to the discharge.

Seplos V1.5D counts a fixed 50 mA standby drain in its discharge counter.

**What OpenSeplos does.** The count goes into the SOC in exact fixed-point
steps; the efficiency applies to charge only; and a standby drain is
counted all the time. It starts at V1.5D's 50 mA and is learned at each
full charge from the count's error (0-300 mA, a moving average over clean
full-to-full intervals, kept in the EEPROM). It is counted all the time,
not only at rest: in 41 full-to-full cycles the error followed the time,
not the time at rest. Replay of the recorded history: the SOC at a full
charge was 0.54 % high on average before, 0.03 % low after.

Code: `soc/ekf.rs`, `soc/learn.rs`, `soc/system.rs` · Seplos: V1.5D `coulomb_counter_update()` (its 50 mA drain)

### 27. The SOC's hysteresis never built up
**Status:** Fixed · **Area:** SOC estimator · **Origin:** OpenSeplos

**What happened.** The estimator's voltage hysteresis (up to ±8 mV,
following the charge throughput) was an integer in µV, and each 200 ms
step's change was truncated. On a 290 Ah pack, a current below about 13 A
moved it by less than 1 µV a step, so it stayed at 0. The rest corrections
ran without it.

**What OpenSeplos does.** The hysteresis is a float. In replays of the
recorded history, the corrections at rest in the 60-70 % band became
smaller (on average 2.7 % → 1.9 %), and the SOC after them closer to the
count.

Code: `soc/ekf.rs` (`track_hysteresis`)

### 28. No range check on config writes
**Status:** Fixed · **Area:** Config writes · **Origin:** Seplos

**What Seplos does.** It takes every value written over Modbus: a
tool or a typo can switch a protection off or set a limit no cell
survives.

**What OpenSeplos does.** The config a write to 0x1300, 0x1400, 0x1800 or
0x151B (factory reset) would produce is checked first. A write that
breaks a rule the current config keeps gets exception 03 (no reply on
RS485, Seplos's rule for 03) and changes nothing; the firmware log names the
rule. The rules:
- the cell count 1-16, and only what the AFE sees;
- alarm, protection and release in the right order for the cell and pack
  voltages, currents, temperatures and SOC;
- bounds: LiFePO4 cell over-voltage at most 3800 mV; Li-ion only with a
  Li-ion high alarm and over-voltage at most 4300 mV; cell under-voltage at
  least 2000 mV, cell under-voltage failure at least 1500 mV; pack limits
  within the cell count times the cell limits; over-current at most 320 A;
  charge and discharge request currents at most 200 A (entry 44);
  over-temperature at most 80 °C (MOSFET 120 °C); under-temperature at
  least -40 °C;
- the cell over-voltage, pack over-voltage and cell under-voltage
  protection switches stay on.

A rule that a page from the Seplos firmware already breaks is enforced only
once the config keeps it. The development pack's page and Seplos's defaults
pass.

Code: `config/write.rs` (`check`, `Rule`), `comms/modbus/handler.rs` · Seplos: `modbus_write_config()`, `modbus_write_switches()`, `modbus_write_protocol()`, `parameter_reset()`

### 29. A temperature sensor count of 0 silences the temperature protection
**Status:** Fixed · **Area:** Temperature · **Origin:** Seplos

**What Seplos does.** Seplos (V1.43l and V1.5D) accepts a temperature
sensor count of 0. Its temperature summary then checks no sensor: the cell
temperatures read 0 °C, and 70 °C, -25 °C or -48 °C on the cells raise no
alarm, no protection and no NTC failure; the MOSFETs stay on. Setting 0
while a protection or the NTC failure is active clears them.

**What OpenSeplos does.** The sensor count is at least 1 (and at most 4,
entry 22); a written 0 reads back as 1.

Code: `config/apply.rs`, `measure/temp_filter.rs` · Seplos: `temperature_summary()`, `apply_config_changes()`

### 30. The small EEPROM records had one copy
**Status:** Fixed · **Area:** Storage · **Origin:** OpenSeplos

**What happened.** OpenSeplos keeps its own small records in the EEPROM:
the settings, the SOC learning (drain, capacity anchor), the balancing
learner and the charge limit (IR and cold modes, resistance baselines).
They were written in place, so a power cut during a save lost the record:
the learning started again, and a torn settings record fell back to the
defaults (bank mode off, 19200 baud).

**What OpenSeplos does.** Each record is kept twice, each copy ending in a
sequence number and a CRC. A save goes to the copy not in use, with the
next number; a start takes the valid copy with the higher number. A save
cut short at any byte leaves the copy before it, and a save the EEPROM did
not take is not counted. The two copies are on different EEPROM pages.
Records from older builds are taken over at the first start and the second
copy written from them; older builds still read the first copy. Each page
is written as often as before or less. The full-charge time keeps one copy
(a lost record only restarts the full-charge request's count).

Code: `storage/copies.rs`, `storage/persist_task.rs`, `storage/settings.rs`, `soc/learn.rs`, `outputs/balance_learn.rs`, `charge/ccl.rs`; the EEPROM map in `storage/history.rs` (`eeprom_map` test)

### 31. Another BMS's frame counted as the inverter's keepalive
**Status:** Fixed · **Area:** Inverter CAN · **Origin:** OpenSeplos

**What happened.** The pack took CAN frames 0x305 and 0x35E as a sign that
the inverter is alive (DVCC lowers the limits when the inverter is lost).
But 0x35E is a BMS's own manufacturer frame: in the emulator another BMS's
0x35E kept a lost GX looking alive, so the limits never came down. Seplos reads
no inverter frame at all.

**What OpenSeplos does.** Only 0x305 and 0x307 count (a Victron GX sends
both about once a second), as in bank mode. An inverter that sends neither
is never treated as lost, as before for inverters without 0x305.

Code: `comms/can/task.rs` (`process_rx_frame`)

### 32. Anyone in BLE range could write everything
**Status:** Fixed · **Area:** BLE · **Origin:** Seplos

**What Seplos does.** The BLE module has no PIN and no pairing, and
Seplos serves it with the same Modbus handler as the wired ports. A phone in
range can change the config, run the MOSFET tests, power the pack off or
start the bootloader.

**What OpenSeplos does.** BLE is read-only: it answers FC01 and FC04 only,
and every other request gets exception 01 and changes nothing. The phone
app's monitoring is unchanged. Config, firmware and bootloader updates need
a wired port.

Code: `comms/modbus/handler.rs` (`refuse_on_port`) · Seplos: `ble_at_sequence()`, `modbus_dispatch()`

### 33. Repeated calibrations drift without end
**Status:** Fixed · **Area:** Calibration · **Origin:** Seplos

**What Seplos does.** Seplos bounds each calibration round only (cells
within 50 mV, the current within 40 A). Repeating the cell calibration
(0x150F) walks every cell reading about 50 mV a round, and the result is
saved in the calibration page, which a factory reset keeps. The zero
current calibration (0x150D) accepts up to 40 A flowing.

**What OpenSeplos does.** Cell gains stay within ±10 % of nominal; the
current gain within half to twice Seplos's default, and each round within 10 %;
the zero current only with at most 2 A flowing, and the stored offset worth
at most 2 A. A result outside answers exception 03 and changes nothing.

Code: `config/secondary.rs` (`bounds`) · Seplos: `calibrate_cell_voltages()`, `calibrate_current_gain()`, `calibrate_zero_current()`

### 34. Every config save erased the flash pages
**Status:** Fixed · **Area:** Config storage · **Origin:** Seplos

**What Seplos does.** Seplos saves inside the Modbus handler at every
write: two flash pages erased and programmed (the CPU stalls 40-80 ms) each
time. A tool that repeats a write, or writes in a loop, wears the pages.

**What OpenSeplos does.**
- A page that already holds the same data is not written.
- Saves are coalesced per page pair (config; calibration and identity). The
  first save is written at once, as Seplos; after that at most one per 30 s. A
  write within that time changes the RAM copy at once (every reader and a
  read-back see it), and the newest data is written when the 30 s have
  passed. A burst of writes costs two saves; a flood at most one erase per
  page per 30 s.
- A waiting save is written before every deliberate end of the run: a reset
  or bootloader start over Modbus (0x1518, 0x1519), a power-off, and when
  the watchdog is about to reset the MCU.

**Trade-off.** A crash or a loss of power loses the writes of the last
30 s. The crash handlers do not write the page on purpose: RAM may be what
crashed, and a corrupt page with a good checksum would outlive the reset.

Code: `config/store.rs` (`Coalesce`, `MIN_INTERVAL_MS`), `config/runtime.rs` (`save_due`, `flush_pending`) · Seplos: `save_config_page()`, `save_calibration_page()`

### 35. A failed current read kept the last current
**Status:** Fixed · **Area:** Current measurement · **Origin:** Seplos

**What Seplos does.** Seplos does not notice a failed read of the
current-sense chip: the current keeps its last value and no failure is
raised. A frozen discharge current keeps the pack "discharging": the
charge MOSFET stays on, the charge protections are not checked, and an
over-voltage protection is released every pass, so the pack can be
overcharged until a restart. A frozen charge current keeps the discharge
MOSFET on the same way.

**What OpenSeplos does.** After 10 failed reads in a row (about 1 s) the
current is 0, the pack idle, both MOSFETs off and CCL and DCL 0. It raises
the "AFE" failure (there is no failure bit for the current sense), so
BMS-Studio and the GX show an AFE or internal failure; the firmware log
names the current sense. It recovers after 10 good reads; after 60 s the
pack shuts down, as for any failure.

Code: `measure/fuel_gauge_task.rs`, `measure/current.rs` (`GaugeWatch`), `bms_task.rs` · Seplos: `current_sense_read()`

### 36. A short circuit while charging was closed into again
**Status:** Fixed · **Area:** Protection · **Origin:** Seplos

**What Seplos does.** While the pack is charging, Seplos turns the
discharge MOSFET on regardless. A short circuit is cleared by the charge
current without counting a release, and the precharge closes the discharge
MOSFET into the short about every 400 ms (about 7 times) until the pack
stops charging. The short-circuit lock never builds up.

**What OpenSeplos does.** A new short circuit is held for 25 passes against
the charge side, is released and counted only by its own release delay
(the over-current release delay setting), and keeps the discharge MOSFET
off while charging.

Code: `alarms/current.rs` (`SC_HOLD_TICKS`), `outputs/mosfet_drive.rs` (`control`) · Seplos: `discharge_fet_control()`, `drive_mosfet_pins()`, `discharge_overcurrent_protection()`, `charge_overcurrent_protection()`

### 37. A failure froze the pack state; failures did not stop the CCL
**Status:** Fixed · **Area:** Protection · **Origin:** Seplos

**What Seplos does.** A failure that starts while discharging keeps
the pack state at "discharging", so the charge MOSFET stays on until the
shutdown after 60 s. NTC and aerosol failures leave the CCL up. Seplos raises
the AFE failure only after about 25 s without a good read.

**What OpenSeplos does.** A failure that forces both MOSFETs off lets the
state fall back to idle once the current stops (the two MOSFET failures
keep Seplos's behavior). The MOSFET rules are unchanged: the charge MOSFET
stays on while discharging, as Seplos, for its body diode. DVCC sends CCL 0 for
every failure except the discharge MOSFET one, DCL 0 for every failure
except the charge MOSFET one, and both 0 after 2 s without a good AFE read.
The `c-limits` build keeps Seplos's limits.

Code: `protection/faults.rs`, `comms/can/limits.rs` (`gate_limits`), `measure/afe.rs` (`STALE`) · Seplos: `update_charge_state()`, `compute_charge_discharge_limits()`, `afe_link_watch()`

### 38. Tasks caught up after a stall
**Status:** Fixed · **Area:** Robustness · **Origin:** OpenSeplos

**What happened.** After a stall, embassy's `Ticker` ran every missed
period back to back. Delays counted in passes then ran out without real
time passing.

**What OpenSeplos does.** The 100 ms pass and the SOC task drop missed
passes beyond one period (and log it). The 1 ms task catches up at most
100 ms (its delays count real milliseconds, as Seplos's timer interrupt) and
drops the rest.

Code: `platform/cadence.rs`, `bms_task.rs`, `soc/system.rs`, `one_ms_task.rs`

### 39. The heater had no over-temperature interlock
**Status:** Fixed · **Area:** Heater · **Origin:** Seplos

**What Seplos does.** The heating request and the heater MOSFET
test (Modbus 0x1514) switch the heater on at any temperature.

**What OpenSeplos does.** Both are blocked during a cell, ambient or MOSFET
over-temperature protection and during an NTC failure. The cooling request
("Heat dissipation turned on", which uses the same MOSFET) is not blocked.

Code: `outputs/mosfet_drive.rs` (`heater_blocked`) · Seplos: `heater_control()`

### 40. Bank: pack-to-pack frames are not authenticated
**Status:** Partly fixed · **Area:** Bank · **Origin:** OpenSeplos

**What happened.** A review of bank mode (OpenSeplos's own pack-to-pack
protocol, off by default) found that anything on the bus was trusted. A
WRITE was taken from any address 1-16, and every block change saved the
inverter protocol setting to flash (two page erases at the broadcast
rate). Heartbeats from unused addresses counted as packs, multiplying the
bank's CCL and DCL. A noisy bus made the master yield with no one to take
over. A pack lost with its MOSFETs on dropped out of the limits after 11 s.
A duplicate NAME made packs ignore each other.

**What OpenSeplos does.**
- Only packs heard claiming an address count, and at most as many as the
  address chain reports.
- WRITEs are taken only from online packs that claimed their address.
- Block saves wait 3 s and happen at most every 10 s (EEPROM) and once an
  hour (the inverter protocol setting in flash).
- The longest absorption is at most 6 h.
- A master whose CAN controller is error-passive keeps its role.
- A pack lost with its charge path open, or a duplicate NAME, sets the
  bank's CCL to 0 (Modbus 0xA025 bits 5 and 1).

`cargo bank-sim --attack fake|fake-claim|write|noise|dup`: every attack
broke an invariant before, none after.

**Still open.** A device that runs the whole protocol (claims, heartbeats)
counts as a pack. Only authenticated frames (a MAC with a bank key) would
stop it.

Code: `bank/sysconfig.rs` (`SaveGate`), `bank/table.rs`, `bank/aggregate.rs`, `bank/node.rs`, `comms/can/bank_task.rs`; design `bank/DESIGN.md`

### 41. Bank: a follower does not protect itself without a master
**Status:** Open · **Area:** Bank · **Origin:** OpenSeplos

**What happens.** In bank mode the master adds up the packs' limits and
sends them to the inverter; a follower's own CCL reaches the inverter only
through the master. A follower keeps all its own protections, but if it
hears no master for a while (a bus fault, a master that is gone), nothing
holds its charge current to its own CCL before those protections act.

**What OpenSeplos does.** Today the master stops the bank's charging when
it loses a pack with its charge path open (entry 40).

**Still open.** A follower that hears no master for some time could hold
its own DVCC CCL with its charge MOSFET or the current limiter.

Code: would be `outputs/mosfet_drive.rs`

### 42. Fixed charge curve, not scaled to the pack
**Status:** Fixed · **Area:** Charge limit · **Origin:** Seplos

**What Seplos does.** Seplos caps the CCL by the highest cell voltage:
100 % of 200 A (the board's rating) up to 3420 mV, 50 % at 3450 mV, 20 % at
3500 mV, 0 at 3550 mV, whatever the pack's capacity or config. A 100 Ah
pack gets twice the C-rate of a 200 Ah one; the 0 A point ignores the
configured cell alarm; and on the raw cell voltage the curve cuts the
current far from full (entry 43).

**What OpenSeplos does.** In the default build, DVCC caps the CCL with a
backstop derived from the pack: 1C of the rated capacity up to 100 mV below
DVCC's cell stop voltage, 0.3C at 50 mV, 0.1C at 10 mV, 0 at the stop. It
is only a ceiling: the over-voltage taper, the top-cell regulation and the
state-of-power limit (entry 43) do the work. The `c-limits` build sends
Seplos's curve. In every build Seplos's curve still sets the charge current limit
BMS-Studio shows, and Seplos's cells-full latch at 3550 mV is unchanged.

Code: `charge/derating.rs` (`ChargeCurve::Backstop`), `comms/can/limits.rs` (`dvcc_config`) · Seplos: `interpolate_derating_curve()` (curve; tables `charge_curve_table_lifepo4`, `charge_curve_table_li_ion`), `compute_charge_discharge_limits()`

### 43. The charge limit ignores the cells' resistance
**Status:** Fixed · **Area:** Charge limit · **Origin:** Seplos

**What Seplos does.** Its charge curve (entry 42) reads the raw
highest cell voltage. While charging that voltage is high by the current
times the cell's resistance (on the development pack about 1.2 mΩ per cell
at 10-15 °C: about 120 mV at 100 A), so the current is cut with the cells
far from full.

**What OpenSeplos does.** In the default build:
- The balancing learner measures each cell's resistance (per 5 °C band).
  The value is used only once it passes its checks (enough windows in this
  run, a plausible range, a small spread, agreement with the neighbouring
  band, no fast change, cells within ±50 %).
- With a trusted resistance, DVCC applies the backstop and the
  over-voltage taper to the cell voltage less the resistive part (at most
  30 mV), and adds a state-of-power limit: the current that settles the
  worst cell 5 mV below the stop voltage (with the cell polarization the
  SOC estimator expects still to come). The result is never above the
  backstop 30 mV lower; from the top-cell target up it is the plain
  backstop.
- Also added, independent of the resistance: a cold limit on the C-rate by
  the lowest cell temperature (lithium plating): 0.1C at 0 °C, 0.2C at
  5 °C, 0.5C at 10 °C, 1C from 15 °C. It is on by default; DVCC's own
  temperature window still applies, and the lower of the two wins.
- Anomalies (a band or cell rejected, a cell's resistance rising from its
  baseline) are reported, not acted on.

Settings: Modbus 0xA009 (IR mode), 0xA00A (cold limit), 0xA00B (forget the
learned resistances, e.g. after a busbar repair); FC04 0xA060 shows the
limiters and the model (`tools/osettings.py --ccl`). Replay on recordings:
`cargo ccl-replay`.

Code: `charge/ccl.rs`, `outputs/balance_learn.rs`; test plan `charge/CCL_TESTPLAN.md`, design `comms/can/VICTRON_CVL.md`

### 44. Nothing held the limits to the board's rating
**Status:** Fixed · **Area:** Charge limit · **Origin:** OpenSeplos

**What happened.** The charge and discharge request currents were the only
cap on DVCC's CCL and DCL, and nothing kept them within the board's 200 A.
(Seplos's charge curve caps its CCL at 200 A, but not its DCL.) The limiters
scaled to the pack could also show more than the hardware carries (on a
290 Ah pack, 1C is 290 A).

**What OpenSeplos does.** DVCC takes the request currents at most 200 A in
both directions. A config write with either above 200 A is refused
(exception 03, entry 28). The 0xA060 block shows each limiter at most the
request current in force.

Code: `comms/can/limits.rs` (`BOARD_RATED_A`, `dvcc_config`), `config/write.rs` (`Rule::RequestCurrent`), `charge/ccl.rs` (`report`)

### 45. External switch off at power-on closed the MOSFETs
**Status:** Fixed · **Area:** Power · **Origin:** Seplos

**What Seplos does.** Seplos (V1.43l and V1.5D) counts the activation
input (a source such as an inverter on the output terminals) as a press of
the power button. With "External switch control" on and the switch off,
it still ends the start-up in standby and closes the MOSFETs after 2.8 s.
They open again only at about 6 s, after the switch's request and a
blocking LED pattern. After the 60 s shutdown sequence the pack returns to
standby and closes them again, about every 62 s, for as long as the
activation input stays active. On the development pack with a MultiPlus
this connected the battery briefly at every power-on, and the board lost
power in a loop.

**What OpenSeplos does.** Start-up ends in the off state when the switch
was off for the last 16 ms of the start-up window. At the 60 s timeout the
pack stays off while the switch's request stands and the switch is off.
Switched on again, the pack returns to standby as Seplos does: at the timeout,
or once the activation input is released. In the emulator, with the switch
off from power-on the MOSFETs never close; a later switch-off behaves as
before.

Code: `power/key.rs` (start-up window), `power/shutdown.rs` (`switch_keeps_off`); pins PE10 (switch), PE11 (activation) · Seplos: `startup_window()`, `external_switch_check()`, `emergency_shutdown_check()`, `shutdown_sequence()`, `shutdown_led_pattern()`

### 46. Inverter CAN silent for 5 s after a start
**Status:** Deliberate difference · **Area:** Inverter CAN · **Origin:** Seplos

**What Seplos does.** V1.43l's protocol scheduler starts the
inverter CAN only 5 s after the start. With the bootloader's 1 s window
that is about 6.5 s of silence after every reset, longer than the Victron
GX's 5 s battery timeout: the GX loses the battery at every restart. V1.5D
starts CAN at start-up, but its first frame also comes about 5 s after the
reset. Neither sends a frame without measurements.

**What OpenSeplos does.** CAN starts at start-up, as in V1.5D, and the
first frame waits only for the first measurement pass (about 0.5 s). As in
Seplos, no frame is sent without measurements; as in V1.5D, CCL and DCL are 0
until the start-up window is over.

Code: `comms/can/task.rs` (`start`, `bms_task::FIRST_PASS_DONE`) · Seplos: `protocol_scheduler()` (V1.43l), V1.5D `can_init()` (CAN start)

### 47. The "Auto forced output" switch cannot be set
**Status:** Open · **Area:** Power · **Origin:** Seplos

**What Seplos does.** Seplos clears the "Auto forced output" switch at
start-up and after every switch write, so it always reads back off. Two
features depend on it and so never run:
- the automatic forced-output windows: during an under-voltage protection,
  the output is let through for a while, a limited number of times;
- the under-voltage sleep: instead of powering off at the end of the
  shutdown sequence, the pack would sleep (Stop mode), wake on the RTC
  chip's timer ("Forced output split"), measure and protect again, and power
  off only after the set number of attempts.

A pack in under-voltage protection always powers off at the end of the
shutdown sequence.

**What OpenSeplos does.** The same as Seplos: the switch is cleared the same
way. The forced-output windows are ported but cannot run; the sleep is not
ported.

**Still open.** Making either work would be a new feature, not parity (the
sleep needs Stop mode and an RTC wake-up).

Code: `config/apply.rs`, `alarms/voltage.rs` (`uv_override`), `power/shutdown.rs` (module docs) · Seplos: `apply_config_changes()` (switch cleared), `power_off_or_sleep()`, `enter_stop_mode()` (Stop mode)

## Seplos functions named in this file

The names are OpenSeplos's: the binary has none. Addresses are in the
48200 application images V1.43l and V1.5D. "(inside)": the address cited
is an instruction inside the function, not its start; the start is given
where it is known. "(data)": a table in flash, not a function. "—": not
cited, or not located.

| Name | V1.43l address | V1.5D address | What it does |
|---|---|---|---|
| `adc_dual_moving_average` | — | — | two-stage moving average of ADC samples (entry 13) |
| `afe_link_watch` | 0x08008700 | — | restarts the AFE link after 2 s without a good cell read |
| `apply_config_changes` | 0x0801448C; 0x08014530 (inside) | — | derives limits and timers from the config at start-up and after a write; clears "Auto forced output" |
| `ble_at_sequence` | 0x080093AC | — | the BLE module's AT command set-up |
| `build_can_limits_frame` | 0x08016AB0 | — | builds CAN frame 0x351 (CVL, CCL, DCL) |
| `bus_fault_handler` | 0x0800A056 | — | BusFault handler: LED code, loops forever |
| `calibrate_cell_voltages` | 0x0800A774 | — | Modbus 0x150F cell voltage calibration |
| `calibrate_current_gain` | 0x0800A6C4 | — | Modbus 0x150E current gain calibration |
| `calibrate_soc_from_voltage` | 0x08010DE0 | — | sets the SOC from the rest cell voltage |
| `calibrate_zero_current` | 0x0800A714 | — | Modbus 0x150D zero-current calibration |
| `can_init` | — | 0x0800AA9C | starts the inverter CAN at start-up (V1.5D only) |
| `cell_step_limits` | 0x0800AE34 | — | how far a cell reading may move per 100 ms, from the current |
| `cell_step_table` (data) | 0x0801DD56 | — | current-to-step table for `cell_step_limits` |
| `cell_voltage_alarms` | 0x0800DA5C; 0x0800DB6E (inside) | — | cell high/low and difference alarms, per-cell bitmaps |
| `cell_voltage_chain` | 0x0800C510 | — | cell voltages: average, gain, wire-drop compensation, step limit |
| `charge_curve_table_li_ion` (data) | 0x0801DC3E | — | Li-ion charge current curve by highest cell voltage |
| `charge_curve_table_lifepo4` (data) | 0x0801DC2E | — | LiFePO4 charge current curve by highest cell voltage |
| `charge_overcurrent_protection` | 0x0800E050; 0x0800E0A0 (inside) | — | charge over-current protection and its release |
| `charge_temperature_checks` | 0x0800DD2C; 0x0800DE16 (inside) | — | charge temperature alarms and protections, per-sensor bitmaps |
| `compute_charge_discharge_limits` | 0x08014AC8 | — | the charge and discharge current limits, cells-full latch |
| `coulomb_counter_update` | 0x0800EEF8; 0x0800EFB4..0x0800EFEA (inside) | 0x0800F290; 0x0800F45A (inside) | counts charge into the SOC, the discharge counter, the SOC jumps |
| `current_sense_read` | 0x080119EC | — | reads the current-sense chip, applies offset, gain and temperature correction |
| `current_temp_correction` | 0x0800E340 | — | the current's temperature correction term |
| `current_to_charge_rate_lookup` | 0x0800FCB4 | — | current-dependent factor on the counted charge |
| `discharge_fet_control` | 0x0800E4DC | — | decides whether the discharge MOSFET is on |
| `discharge_overcurrent_protection` | 0x0800E418; 0x0800E4B4 (inside) | — | discharge over-current and short-circuit protection and release |
| `drive_mosfet_pins` | 0x0801058C; 0x0801066E (inside) | — | MOSFET pin levels and the precharge |
| `emergency_shutdown_check` | 0x0800EB9C | — | switches an idle pack off on request |
| `enter_stop_mode` | 0x0801ADF8 | — | puts the MCU in Stop mode |
| `external_switch_check` | 0x0800E7E0 | — | reads the external on/off switch (PE10) |
| `failure_checks` | 0x0800D0E0; 0x0800D2B8..0x0800D434 (inside) | — | the failure bits; at its end the aerosol input |
| `filter_current` | 0x0800C85C | — | mean of the last 20 currents, pack current |
| `hard_fault_handler` | 0x0800FA36 | — | HardFault handler: LED code, loops forever |
| `heater_control` | 0x0800EA58 | — | switches the heater MOSFET |
| `interpolate_derating_curve` | 0x0801515E | — | interpolates the charge current curve |
| `limiter_current_shift` | 0x0800C8EA | — | reports the pack current 1 A low through the current limiter |
| `mem_manage_handler` | 0x080108BC | — | MemManage handler: LED code, loops forever |
| `modbus_dispatch` | 0x0800A004 | — | Modbus request dispatcher of the RS485 and BLE ports |
| `modbus_read_handler` | 0x08012090 (inside) | 0x080127A4 (inside) | Modbus register reads, here the 0x1800 block |
| `modbus_write_config` | 0x0801235A (inside) | — | Modbus FC10 0x1300 config write |
| `modbus_write_identity` | 0x0801299A (inside) | — | Modbus FC10 0x1700 product identity write |
| `modbus_write_protocol` | 0x080129B0 (inside) | — | Modbus FC10 0x1800 inverter protocol write |
| `modbus_write_switches` | 0x080121D0 | — | Modbus FC0F 0x1400 switch (coil) write |
| `nmi_handler` | 0x080108C6 | — | NMI handler: LED code, loops forever |
| `ocv_table_li_ion` (data) | 0x0801DC66 | — | Li-ion voltage-to-SOC table |
| `ocv_table_lifepo4` (data) | 0x0801DCB6 | — | LiFePO4 voltage-to-SOC table |
| `ocv_to_soc` | 0x08010D18 | — | interpolates the SOC from a cell voltage |
| `parameter_reset` | 0x08014614 | — | Modbus 0x151B factory reset |
| `power_off_or_sleep` | 0x08014238 | — | ends the shutdown sequence: power off, or Stop-mode sleep |
| `process_adc_readings` | 0x08008B98; 0x08008BDC (inside) | — | ADC channels to raw temperatures and the output voltage ratio |
| `protocol_scheduler` | 0x0801172C | 0x08011E64 (inside) | runs the inverter protocol; answers the LCD's protocol-list query |
| `protocol_table` (data) | — | 0x0801FB80 | the inverter protocol list (25 entries in V1.5D) |
| `save_calibration_page` | 0x0800A634 | — | erases and writes the calibration and identity flash page |
| `save_config_page` | 0x08014690 | — | erases and writes the config flash page |
| `shutdown_led_pattern` | 0x08010580 | — | the blocking LED pattern at the start of the shutdown sequence |
| `shutdown_sequence` | 0x08014900 | — | the 60 s shutdown sequence after an off state |
| `soc_alarm_protection` | 0x0800F184; 0x0800F266 (inside) | — | SOC alarm and protection; releases voltage protections |
| `soc_capacity_learning` | 0x0800F464 | — | learns the capacity from full charges |
| `soc_fault_adjustment` | — | — | sets the SOC to 0 % or 100 % on a fault |
| `soc_voltage_drift_correction` | — | — | nudges the SOC toward the voltage |
| `startup_window` | 0x0800ED54 | — | the 2.5 s start-up window: button, activation input |
| `system_init` | 0x08009D06 (inside) | — | start-up; copies the charge voltage for CAN |
| `temperature_average` | 0x0800F338 | — | 40-sample means of the temperature channels |
| `temperature_summary` | 0x0800D9C0 | — | max, min, mean temperature; out-of-range bitmap |
| `update_charge_state` | 0x0800AB64 | — | the pack state (charging, discharging, standby) |
| `update_cycles_and_soh` | 0x0800D448 | 0x0800D7BC | cycles and SOH from the total discharge |
| `usage_fault_handler` | 0x08015154 | — | UsageFault handler: LED code, loops forever |
| `wwdg_irq_handler` | 0x08015340 | — | window watchdog refresh interrupt (never enabled) |
