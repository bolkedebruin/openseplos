# Known issues of the C firmware, and deliberate differences

Issues found in the C firmware (V1.43l, V1.5D where noted) while porting it,
with what OpenSeplos does about them. "(fixed)" and "(deliberate)" entries
differ from C on purpose; the others document C.

## C's SOC code (entries 1-14)

OpenSeplos does not run C's SOC code: the SOC is its own estimator
(`soc/ekf.rs`) with capacity learning (`soc/capacity.rs`). Entries 1-10 and
12-14 are C's coulomb counter, OCV recalibration, filters and capacity
learning, kept as a record of what C does (a port of that code was removed;
see git history before the `soc/` cleanup). Only the cycle count and SOH
are C's (`soc/aging.rs`, entry 11).

## Critical Bugs (from original firmware)

### 1. Li-ion OCV table entry 16: 4943mV
**C, as the old port named it:** `OCV_SOC_TABLE_LI_ION[16]` (not run by OpenSeplos)
**Firmware:** 0x0801DC66 + offset 32

Entry 16 has threshold 4943mV, which is far above any Li-ion cell voltage (max ~4.2V).
This breaks table monotonicity: entries go 3842 → 4943 → 4053, so the interpolation
between 700-900 permille SOC is completely wrong. Any cell voltage between 3842-4053mV
skips straight from 700 to ~900 permille.

**Fix:** Replace 4943 with ~3950mV based on standard Li-ion NMC OCV curves.

### 2. 16-bit truncation in OCV interpolation
**C, as the old port named it:** `ocv_to_soc()` (not run by OpenSeplos)
**Firmware:** 0x08010D18

The interpolation computes `(delta_soc * offset & 0xFFFF) / delta_thresh`, truncating
the numerator to 16 bits. This is an artifact of ARM Thumb 16-bit multiply instructions.
When `delta_soc * offset > 65535` (which happens in the LiFePO4 plateau: 297→614 SOC
over 16mV), the result wraps and gives incorrect interpolation.

**Fix:** Use full 32-bit math.

### 3. Coulomb counter boundary skip
**C, as the old port named it:** `coulomb_count_tick()` (not run by OpenSeplos)
**Firmware:** coulomb_counter_update

When `accumulated_charge == -capacity_per_tick` exactly, the SOC decrement is skipped
due to `!=` check instead of `<`. This is a rare boundary condition but technically
causes a 1-permille error that accumulates over many cycles.

**Fix:** Change condition to `accumulated_charge <= -capacity_per_tick`.

---

## SOC Accuracy

### 4. No rest period before OCV recalibration
**C, as the old port named it:** `calibrate_soc_from_voltage()` (not run by OpenSeplos)
**Firmware:** 0x08010DE0

The firmware recalibrates SOC from voltage immediately when the battery enters idle
(charge_state == 0), without waiting for electrochemical equilibrium. Li-ion cells
need 30-60 minutes of rest for accurate OCV readings; LiFePO4 may need longer due to
the flat voltage plateau. Recalibrating too early gives a SOC biased by the prior
charge/discharge direction.

**Improvement:**
- Require configurable rest period (e.g., 30 min with |current| < 50mA)
- Track voltage stability (dV/dt < threshold) before accepting OCV
- Weight OCV reading against coulomb counter instead of fully replacing it

### 5. LiFePO4 flat plateau makes OCV imprecise
**C, as the old port named it:** `OCV_SOC_TABLE_LIFEPO4` (not run by OpenSeplos)
**Firmware:** 0x0801DCB6

The LiFePO4 plateau (3308-3348mV spans SOC 297-993 permille) means a 40mV range
covers 70% of the SOC range. Any measurement noise or temperature variation causes
large SOC jumps during OCV recalibration.

**Improvement:**
- Rely primarily on coulomb counting in the 30-99% range
- Only use OCV for endpoint calibration (< 20% and > 95%)
- Add hysteresis or confidence weighting based on voltage stability

### 6. Asymmetric voltage drift bias
**C, as the old port named it:** `voltage_drift_correction()` (not run by OpenSeplos)
**Firmware:** soc_voltage_drift_correction

The drift timers are asymmetric: 3000 ticks (~10 min) to decrement SOC vs 6000 ticks
(~20 min) to increment. This biases SOC downward over time, which may be intentional
(conservative) but causes premature low-battery warnings.

**Improvement:**
- Use symmetric or configurable timers
- Apply drift only after a proper rest period
- Use OCV table directly instead of separate config thresholds
- Apply larger corrections less frequently rather than ±1 permille

### 7. Idle discharge floor too aggressive
**C, as the old port named it:** `idle_discharge_check()` (not run by OpenSeplos)
**Firmware:** coulomb_counter_update

After 18000 ticks (~1 hour) at idle above the chemistry voltage threshold, SOC is
floored to 200 permille (20%). Self-discharge happens over weeks, not hours. A battery
sitting at 3.3V/cell LiFePO4 still has ~30% real capacity.

**Improvement:**
- Make the floor and timer configurable
- Use a self-discharge model (e.g., 0.1%/day) instead of a hard floor
- Consider the floor is only appropriate for detecting a stuck SOC indicator

---

## Coulomb Counting

### 8. No current offset calibration
**C, as the old port named it:** `coulomb_count_tick()` (not run by OpenSeplos)
**Firmware:** coulomb_counter_update

The zero-current ADC reading is assumed to be 0. Any shunt amplifier offset (even a few
mV) causes persistent SOC drift. Over 24 hours at 1mA offset, this adds ~24mAh of
phantom charge/discharge.

**Improvement:**
- Auto-calibrate current offset during idle periods (|current| < threshold for >5 min)
- Store calibration in EEPROM
- Apply temperature compensation to the shunt resistor value

### 9. Integer truncation accumulates error
**C, as the old port named it:** `coulomb_count_tick()` (not run by OpenSeplos)
**Firmware:** coulomb_counter_update

All intermediate calculations use i16/i32 with integer division (always truncates
toward 0). Over thousands of ticks, the truncation error accumulates and biases SOC.

**Improvement:**
- Use i64 or fixed-point (e.g., Q16.16) for the accumulator
- Use rounding division instead of truncation
- Or simply increase tick resolution (more ticks per Wh)

### 10. Charge rate factor distorts actual charge transfer
**C, as the old port named it:** `coulomb_count_tick()` (not run by OpenSeplos)
**Firmware:** coulomb_counter_update → current_to_charge_rate_lookup

The `charge_rate_factor` lookup adds a non-linear scaling to the integrated current.
This appears to model charging efficiency (Peukert-like effect) but it's undocumented
and the lookup table is not configurable. At high C-rates it may under-count charge
transfer, at low rates it may over-count.

**Improvement:**
- Document what physical effect the charge rate factor models
- Make the lookup table configurable or derive it from cell datasheet
- Consider separating charge/discharge efficiency factors

---

## Aging Model

### 11. Crude linear aging assumption
**File:** `soc/aging.rs` — `cycles_and_soh()` (used: rt+0x0E, rt+0x0C)
**Firmware:** 0x0800D448 (V1.5D 0x0800D7BC)

`cycles = total discharge × 1.25 / rated capacity` (the total discharge in
10 Ah, rt+0x08; the rated capacity cfg+0xB0 in Ah×100, divided by 1000) and
`SOH = 100 % − 0.1 % per 10 cycles`. That is:
- Linear (ignores the "knee" in aging curves around 80 % capacity)
- Not temperature-dependent (high temperature accelerates aging 2-3×)
- No calendar aging
- The 1.25× factor has no documented physical basis

OpenSeplos keeps it for parity (BMS-Studio, the display and the GX show
these values). The capacity the SOC estimator learns (`soc/capacity.rs`)
would be a better SOH; it is logged, not reported.

---

## Fault Handling

### 12. Fault flags corrupt SOC state
**C, as the old port named it:** `fault_soc_adjustment()` (not run by OpenSeplos)
**Firmware:** soc_fault_adjustment

Overcurrent faults force SOC=0, overvoltage faults force SOC=1000. These overrides:
- Are misleading (battery isn't empty on overcurrent, isn't full on overvoltage)
- Corrupt the coulomb counter accumulated_charge state
- Require a full OCV recalibration to recover accurate SOC

**Improvement:**
- Track faults separately from SOC (let the display layer decide presentation)
- Preserve internal SOC during faults
- Flag that SOC confidence is degraded, triggering recalibration when fault clears

---

## ADC Filtering

### 13. Fixed-depth dual moving average
**C, as the old port named it:** `DualMovingAverage` (not run by OpenSeplos)
**Firmware:** adc_dual_moving_average

The two-stage filter (40 fast × 5 slow = 200 samples) has issues:
- Fixed depth, not configurable
- No reset/flush mechanism (stale data persists after fault recovery)
- Weighted combination during fast-stage fill creates a discontinuity when the
  fast buffer wraps for the first time
- Uses 90 bytes of RAM for ring buffers

**Improvement:**
- Replace with a single-pole IIR/EMA filter: `y = α×x + (1-α)×y`
  - 2 bytes of state instead of 90
  - Configurable smoothing via α
  - No discontinuities
  - Natural impulse response
- Or use a Kalman filter for current estimation if sensor noise characteristics are known

---

## Capacity Learning

### 14. Capacity learning relies on NTC resistance proxy
**C:** capacity learning (not run by OpenSeplos; see `soc/capacity.rs`)
**Firmware:** soc_capacity_learning

The learning mechanism uses NTC reference resistance as a proxy for detecting full-cell
conditions, which is fragile and hardware-dependent. Additionally:
- Only learns from full charge events (partial cycles wasted)
- Forces SOC to fixed values (980/1000) which disrupts coulomb counting
- No bounds on learning result (one bad event can corrupt capacity estimate)

**Improvement:**
- Track Wh transferred between known SOC points (e.g., 20%→80%)
- Use multiple partial-cycle observations with weighted averaging
- Bound capacity changes to ±5% per learning event
- Store learned capacity with a confidence metric
- Implement as a proper state machine with clear entry/exit conditions

---

## Watchdog and recovery

### 15. No working watchdog
**File:** `watchdog.rs`, `boot.rs` (Rust improvement, implemented)
**Firmware:** WWDG handler 0x08015394 -> 0x08015340 (IRQ0), never enabled

V1.43l never touches the independent watchdog (IWDG). It carries a window
watchdog (WWDG) scheme: the early-wakeup interrupt refreshes the watchdog
(CR = 0x7A) freely for about 6 interrupts (counter at 0x2000042C, +0x50 each,
limit 500), then only if the alive flag 0x2000042A bit0 was set since the
last check, or while flash is being written (0x2000042B, set around the
config-page erase/program in 0x0800A634 and 0x08014690). But nothing ever
starts it: there is no WWDG clock enable, no write of CR.WDGA, and no EWI
enable (no reference to CFR 0x40002C04, nor to its bit-band aliases), and
nothing sets the alive flag. It is dead code, probably from a template.

Consequence: if the C firmware hangs, the MCU stays stuck, the MOSFETs keep
their last state and the software protection is gone until a power cycle.
The AFE (SH367309) does not take over: C sets its CONF to 0, so its CHG/DSG
outputs are off and the MCU alone drives the FET gates.

The fault handlers do the same on purpose: HardFault, MemManage, BusFault,
UsageFault and NMI (0x0800FA36, 0x080108BC, 0x0800A056, 0x08015154,
0x080108C6) disable interrupts, show an LED code (0x42/0x43/0x44/0x45/0x49
via 0x08010160) and loop forever, with the FET pins as they were. Only
unexpected interrupts with no handler (DMA1 ch1-4/6/7, ADC, CAN1 RX1/SCE,
DMA2 ch1/2) reset the MCU (stubs calling 0x080109FC). In Rust a fault ends
in a loop too (cortex-m-rt), and the IWDG then resets it.

**Improvement (done in Rust):** the IWDG (~4 s) is started at the top of
`main` and fed only while the supervised tasks (AFE, fuel gauge, ADC, BMS,
SOC, the 1 ms task and CAN) all check in at least once per 2 s
(`watchdog.rs`). A reset counter in `.uninit` RAM (`boot.rs`) starts the
next run in safe mode (outputs off, Modbus on RS485-1 only) after 3 failed
starts in a row; a start counts as good after 60 s with every task
checking in. Trade-off: a reset briefly leaves the outputs
undriven (MOSFETs may switch off), which C never does; a stuck protection
loop is worse.

### 16. "Hardware watchdog" was the aerosol input (fixed)
**File:** `aerosol.rs` (was `protection::faults::HardwareWatchdog`)
**Firmware:** tail of 0x0800D0E0 (0x0800D2B8..0x0800D434)

The port modelled a "hardware watchdog" on GPIOA bit3 that latched and drove
an extra branch in `emergency_shutdown_check`. In C it is the aerosol
fire-suppression input ("Aerosol detection function", config+0xDC bit5;
"normally disconnected mode", bit6; level from the pin, or from Modbus
0x151C when bit1 "LCD display" is set), which sets and clears "Aerosol
alarm" (runtime+0x69 bit7) without latching, and acts only through the
normal MOSFET fault masks. C's emergency_shutdown_check (0x0800EB9C) has no
such condition. The port also never ticked it, so the input did nothing.
Fixed: `aerosol.rs` ports C exactly and runs every protection tick; the
invented branch is gone. PA3 is also USART2 RX: see TODO.md.

## Cell measurement

### 17. Cell step limiter: shared accumulator and 16-bit products (fixed)
**File:** `cell_filter.rs` (fixed 2026-11-26; C's behaviour described below)
**Firmware:** 0x0800C510, step table 0x0800AE34 / 0x0801DD56

After 20 samples C limits how far each cell's output may move per 100 ms
tick: fast in the direction the current pushes, slow against it, and below
1 mV per tick in steps of 1 mV once a counter reaches 10. Two bugs:
- That counter is one byte for all 16 cells (C 0x200000E5 / 0x200000E6),
  so several cells moving against the current share it: each moves less
  often than intended, and cells that are not moving clear it.
- The interpolation `(x - key) * (col_hi - col_lo)` is truncated to 16
  bits before the division. Between 200 and 300 A the fast step is far
  too small (e.g. 250 A gives 3500 + 59464/500 = 3618 instead of 3750),
  and above 300 A (row 6 is the last real row) the lookup reads the
  constants that follow the table in flash.

**Fix (done):** one counter per cell, a 32-bit product, and the last row
from 300 A on. All three only change how fast the reported cell voltage
follows (the protections read these values, so they now see a cell moving
against the current at the intended rate, and above 200 A a cell moving
with it a little sooner). The shared counter's worst case: while charging,
any cell that is still rising clears it, so a falling cell does not move
at all (`sub_mv_steps_per_cell`).

## Parameter writes

### 18. Rejected writes are still saved and applied (fixed)
**File:** `comms/modbus/handler.rs` (`rejected_or`)
**Firmware:** 0x0801235A (FC10 0x1300), 0x080121D0 (FC0F 0x1400), 0x0801299A (FC10 0x1700)

When a write runs past the end of its block, C answers exception 02 but has
already copied the words that fit, and then clamps, saves the flash page and
applies the config anyway (the identity page too). The tool is told
"rejected" while the BMS changed. Fixed: exception 02 changes nothing, RAM
and flash stay as they were. The reply bytes are the same as C's.

### 19. A new charge voltage reaches CAN only after a restart (fixed)
**File:** `config/runtime.rs` (`Runtime::set_config`)
**Firmware:** system_init 0x08009D06 (rt+0xDA = cfg+0xCA), CAN builder 0x08016AB0

The CVL C sends (Pylon, and Victron with `c-limits`) comes from the runtime
copy rt+0xDA, which C fills from cfg+0xCA at start-up only. A charge voltage
written from BMS-Studio is saved but not sent until the next restart. Fixed:
when a write changes cfg+0xCA, rt+0xDA takes it at once (only then, so a
cells-full pack-voltage snapshot in rt+0xDA is not overwritten). DVCC
(the default for Victron) computes its own CVL and is not affected.

## Alarms

### 20. A corrupt cell or sensor count hangs C (fixed)
**File:** `alarms/voltage.rs` (`cell_alarms`), `alarms/temperature.rs` (`sensor_maps`)
**Firmware:** 0x0800DB6E..0x0800DB74 (cells), 0x0800DE16..0x0800DE1C (sensors)

The per-cell and per-sensor alarm bitmaps loop with a byte index against the
16-bit count cfg+0x02 / cfg+0x00. A count of 256 or more (a corrupt config)
never ends the loop: the main loop stops and the watchdog resets the pack,
again and again. Fixed: the loops stop at 16 cells / 8 sensors. For counts
up to 255 the result is the same as C's (the bits past 16 / 8 are 0).

### 21. runtime+0x66 bit0 ("full") is never set (deliberate)
**File:** `alarms/current.rs` (module docs)
**Firmware:** 0x0800EFB4..0x0800EFEA, 0x0800F266

C's coulomb counter sets 0x66 bit0 when an OV protection appears and forces
the SOC to 100 %; with cfg+0xDA bit1 the SOC protection then releases a
latched OV protection once the SOC is below cfg+0xA6, and bit0 also resets
the high-voltage latches. Rust has its own SOC estimator and does not make
the SOC jump, so it does not set bit0 either: without the jump, an SOC
estimate below cfg+0xA6 would release the OV protection at once and the
voltage alarm would set it again on the next tick. The cell OV protection
still releases below cfg+0x18 and on a discharge current.

### 22. More than four temperature sensors stop the pack (fixed)
**File:** `config/apply.rs`, `temp_filter.rs`
**Firmware:** 0x08008BDC (ADC), 0x0800F338 (filter), 0x0801448C (clamp)

The board has four cell NTCs; C's ADC loop writes only rt+0xBE..0xC5, so
the raw channels of sensors 5-8 (rt+0xC6..0xCD) stay 0. BMS-Studio lets
cfg+0x00 (sensor count) go up to 8, and apply_config_changes clamps it
only to 8. With more than 4 the filter averages those zeros into rt+0x44..
as 0 K (-273 °C): the charge and discharge under-temperature protections
switch both MOSFETs off, and the out-of-range map rt+0x75 raises the NTC
failure (cfg+0xDD bit0) after 5 s. The pack stops for a configuration
mistake.

Fix: apply_config_changes clamps cfg+0x00 to the board's four inputs
(`temp_filter::CELL_NTCS`), at start-up and after every config write, so a
written 5..8 reads back as 4 and the pack keeps running. As C's other
clamps, the config page holds the written value until its next save; every
start clamps it again. Test: `alarms::tests::five_sensors_configured_do_not_stop_the_pack`.

### 23. Current temperature compensation against absolute temperature (fixed)
**File:** `current.rs` (`temp_comp_ppm`, `calibrate_current`), `main.rs` (current-sense task)
**Firmware:** 0x0800E340 (correction term, once a second), 0x080119EC (applied)

With cfg+0xDC bit7 ("Current detector temperature compensation", off in
the factory defaults and on the development pack), C scales the current by
`1 - k/10000`, `k = rt+0xD4 * cfg+0xD2 / 10`, where rt+0xD4 is about
`9.79 * T + 41` for the power-board temperature T in °C, faded in over
100 s by a table while the power board is more than 5 K above ambient
with more than 3 A. With the factory factor 8 that is -2.3 % at 25 °C and
-5 % at 60 °C. It corrects against the absolute temperature, so a board
calibrated with the switch off reads 2-3 % low at room temperature once
it is switched on; and a shunt warm from a warm cabinet, not from its own
current, gets no correction at all.

OpenSeplos: the usual model of a drifting shunt. The current reads
`1 + tc * (T - 25 °C)` times too high; it is divided by that, T the
power-board temperature rt+0x56 (the NTC next to the MOSFETs and the
shunt), `tc` = cfg+0xD2 in ppm/K, limited to +-10 %, none while the power
NTC is out of range (rt+0x75 bit9, as C). Same switch, still off by
default. cfg+0xD2 now means ppm/K: the stored 8 gives next to nothing
(0.03 % at 60 °C); C's slope with its factor 8 is 783 ppm/K. Set it from
a measurement of the board's drift. rt+0xD4 shows the applied
compensation in 0.01 %.

### 24. The pack current is shifted 1 A while charging through the limiter (deliberate)
**File:** `measure/current.rs` (`CurrentFilter`)
**Firmware:** 0x0800C85C (current filter), 0x0800C8EA

While charging runs through the current limiter (limiter MOSFET on,
charge MOSFET off, rt+0x67), C reports the pack current rt+0x02 1 A lower
than measured for a filtered current of 11.51..12.49 A, with a hysteresis
flag (C 0x200000F4) that keeps the shift over 11.00..13.00 A. The filtered
currents rt+0x8B / rt+0x85 are not shifted.

It corrects no known error and protects nothing; it only changes what
BMS-Studio, the display and the RS485 protocol show (the development pack has
the passive limiter on, cfg+0xDA bit7). If the limiter circuit made the
shunt read 1 A high, that would need a correction the SOC also gets; there
is no measurement showing it. In Rust rt+0x02 is also the SOC estimator's
input, which would integrate the shifted current.

OpenSeplos: rt+0x02 is the filtered current as measured (while charging
or discharging, else 0, as C).

## Inverter protocol list

### 25. The protocol list names 25 inverters; three protocols run (deliberate)
**File:** `comms/modbus/pcs.rs`
**Firmware:** V1.5D table 0x0801FB80, query 0x08011E64, 0x1800 read 0x080127A4

C reports its 25 protocol table entries over Modbus 0x1800 (BMS-Studio)
and, entry by entry, to the LCD's protocol menu: each an inverter model
(the one Seplos tested with, e.g. "MultiPlus-II 48/3000/35" for Victron)
and a protocol name. OpenSeplos runs two protocols: Victron CAN for
entry 5 and Pylon CAN for every other entry, the RS485 entries included
(it has no RS485 inverter protocol: the Seplos ASCII one was retired on
2026-12-01 for flash space, `attic/rs485_ascii.rs`). Listing 25 promised
23 protocols it does not have.

OpenSeplos: every block says what runs, "Pylon CAN 1.2" or "Victron CAN
3.85" (the versions the frames were checked against, see `pcs.rs`), and the LCD's list is entries 0-5 (1-4 "runs as
Pylon") with C's end marker at 6. The numbers stay C's everywhere: the LCD
downloads its list only when it powers up, which flashing the BMS does
not do, so it keeps writing the previous firmware's numbers (a 0-2 list
with translated writes was tried on 2026-11-26 and refused the LCD's 5).
BMS-Studio's dropdown is its own table with C's numbers, and C reads the
same config page after a downgrade. The block format, the query and the
"over cnt" end marker are C's.

## The SOC estimator (OpenSeplos's own)

### 26. The count reads high by a steady drain, and lost small steps (fixed)
**File:** `soc/ekf.rs`, `soc/learn.rs`, `soc/system.rs`
**Firmware:** C V1.5D counts a 50 mA standby drain in its discharge counter (0x0800F45A); the EKF counted nothing

The EKF counted rt+0x02 only. That current is 0 outside charge and
discharge (the 0.4-0.5 A dead band, `faults::update_charge_state`), and
the BMS's own supply never passes the shunt, so a count from one full
charge to the next came out high: on the development pack by 1.0-1.2 Ah a day
(HA history Jul-Nov 2026, 41 clean full-to-full cycles; batlog 24-28 Nov:
1.44 Ah/day), about 0.4 % of SOC a day. The first full charge under
OpenSeplos (2026-11-28) found SOC at 100 % while 3.3 % more went in.

Also in the count:
- the f32 SOC took each 200 ms step rounded to f32's step near 100 %
  (6.1e-5 ‰): a 1 A step on 290 Ah is 3.1 of them (up to 16 % one way, a
  probe at 5 A for 3 h counted 2.5 % too much), a 50 mA one is 0.16 and
  was lost;
- the 0.998 charge efficiency scaled the discharge too (a capacity 0.2 %
  larger, no correction).

OpenSeplos: the count goes into the SOC in exact 2^-10 ‰ steps; the
efficiency applies to charge only; a standby drain is counted all the
time, starting at C V1.5D's 50 mA and learned at each full sync from the
count's error (`soc/learn.rs`: one estimate per clean full-to-full
interval, 0-300 mA, a moving average by interval length; kept in the
EEPROM). It is counted all the time rather than at rest only: in the 41
cycles the error follows the time (leave-one-out RMS 1.01 Ah), not the
time at rest (1.57 Ah); a term in the discharge throughput was no better
and could not be told from the time.
The physics agrees: the BMS's own supply never passes the shunt, at rest
or not, and the reading's offset (+43 mA against the MultiPlus while
current flows, batlog 24 Nov-2 Dec) scales with the time current flows.

Replay of the firmware's `SocSystem` at its 200 ms step (HA Jul-Nov, 37
clean full-to-full cycles): SOC at a full charge +0.54 % high on average
before (p95 1.04 %; 58.8 Ah charged while it already showed 100 %), -0.03 %
after (p95 0.60 %; 11.3 Ah); the drain learned 46 mA. batlog 24-28 Nov
with the pack's 23 restarts: +1.84 % -> +0.11 %, 56 mA.

### 27. The EKF's hysteresis never built at the firmware's step (fixed)
**File:** `soc/ekf.rs` (`track_hysteresis`)

The hysteresis state (±8 mV, following the charge throughput) was an i32
in µV and each 200 ms step's move was truncated: on 290 Ah a step below
~13 A moves it by less than 1 µV, so it stayed at 0 (3 h of discharge: 0 mV
at 5-10 A, -2 mV at 20 A, -6 mV at 60 A). The rest corrections on the pack
ran without it; replays at 1000 ms steps built it and never showed this.

OpenSeplos: f32. Replay at 200 ms, the count fix alone against the count
fix with this one: batlog 23 Nov-2 Dec (the pack's real restarts; the
replay without it reproduces the firmware's own corrections on the pack
to 0.05 %: +2.70, -1.20, -4.90, +2.10 % against +2.67, -1.21, -4.90,
+2.12 %) the
four rest corrections in the 60-70 % band shrink from 2.73 % to 1.85 % on
average (largest 4.9 -> 4.3 %), and SOC after them is 1.43 % from the
drift-corrected count instead of 1.90 %; with the learned drain 2.70 ->
2.37 % (largest 4.0 -> 3.2 %), 1.88 -> 1.12 %. HA Jul-Nov: the full-to-full
error is unchanged, the 60-70 % corrections are as large (mean 0.93 ->
0.97 %, 24 rests), the largest below 35 % 5.8 -> 4.8 %.


## Open (found in the 2026-12-06 review)

### 28. No range check on config writes (fixed)
**File:** `config/write.rs` (`check`), `comms/modbus/handler.rs`; C 0x0801235A, 0x080121D0, 0x08014614

C takes every value. Now the config a 0x1300, 0x1400 or 0x151B write
would produce is checked first: a write that breaks a rule the current
config keeps gets exception 03 (no reply on RS485, C's rule for 03) and
changes nothing; the firmware log names the rule. Rules: cell count 1-16
and only what the AFE shows; alarm, protection and release order for
cell and pack voltages, currents, temperatures and SOC, with bounds (LFP
cell OV <= 3800 mV, Li-ion only with a Li-ion high alarm and OV <= 4300
mV, cell UV >= 2000 mV, UV failure >= 1500 mV, pack limits within cells
x cell limits, OC <= 320 A, OT <= 80 °C (MOSFET 120 °C), UT >= -40 °C);
the cell OV, pack OV and cell UV protection switches stay on. Rules a
C-era page already breaks are enforced only once they hold. The real
pack's page (2026-11-25 dump) and C's defaults pass.

### 29. An NTC count of 0 silences the cell temperatures (fixed)
**File:** `config/apply.rs`, `measure/temp_filter.rs`; C 0x0800D9C0, 0x0801448C

C (V1.43l and V1.5D, emulator 2026-12-06) takes cfg+0x00 = 0 without a
clamp, at run time and after a reset: its temperature summary loops over
no sensor, so max reads 0 and min 0xFFFF, the cell temperatures 0 °C,
and injected 70 °C, -25 °C or -48 °C raise no alarm, no protection and
no NTC failure (the FETs stay on). Setting 0 while a protection or the
NTC failure is active clears them, with the cells still at -48 °C.
OpenSeplos did the same. Now `apply_config_changes` clamps the count to
at least 1 (and at most 4, entry 22): a deliberate difference, the
count reads back as 1.

### 30. The small EEPROM records have one copy (fixed)
**File:** `storage/copies.rs`, `storage/persist_task.rs`, `storage/settings.rs`,
`soc/learn.rs`, `outputs/balance_learn.rs`, `charge/ccl.rs`

The settings record, the SOC learning record, the balancing record (four
page writes) and the charge limit's record (IR and cold modes, resistance
baselines) were written in place; only the bank record had two slots
(`bank_store`). A power cut during a save lost that record: the learned
drain, capacity anchor, balancing data or baselines started again, and a
torn settings record fell back to its defaults (bank mode off, 19200
baud: safe, but a bank pack drops out).

Now each is kept twice (`storage::copies`, shared with `bank_store`'s
slot choice): every copy ends in a trailer, a sequence number and a CRC-32
of everything before it; a save goes to the copy not in use with the next
number, and a start takes the valid copy with the higher number
(wrapping). A save cut short at any byte leaves the copy before it (host
tests per record, every cut). A save the chip did not take is not
counted: the next one goes to the same copy, never over the one in use.
Copy 0 stays where the single record was; copy 1 is in a page of its
own: settings 1232 (16 bytes: the 8-byte record, then the trailer; copy 0
88..104), SOC learning 1360, charge limit 1488, balancing 1616/1744/
1872/2000 plus a trailer piece per copy at 2128 and 2256 (the map is in
`storage/history.rs`; free tails of history slots 9-17, no page holds
both copies of a record, `history::tests::eeprom_map`).

**Migration.** The SOC learning record had 0 where the sequence number
now is, so an older build's record is a valid copy 0 (sequence 0). The
settings, balancing and charge-limit records of older builds have no
trailer: with neither copy valid, a start takes copy 0 by the record's
own check, and writes copy 1 from it (settings and balancing: the bytes
read, sealed; charge limit: a save of what was loaded) without touching
copy 0; the next save then goes to copy 0. The same copy is made at any
start that finds one valid copy (a save cut short the run before; also
the second start after the update, which writes copy 0 with its trailer
from copy 1: from then on both are complete; emulator, an EEPROM image
with the old records: three starts, then a torn copy 0 of each record
repaired from copy 1), except
the SOC learning's: a copy of a consumed clean record could bring its
counts back after a later crash, so it waits for its next save (at the
latest the clean save before the next reset). Both copies invalid: the
defaults, as before. Older builds read copy 0 as before (the trailers sit
in bytes they ignore or do not read); a downgrade sees copy 0, at most one
save older than copy 1, and what an older build saves is not seen after
going back up while copy 1 holds a valid record.

**Writes (page writes; 24C512, 1 M cycles a page).** Settings: one per
Modbus change, as before, alternating pages 0 and 9, plus one at each of
the first two starts. SOC learning: as before (a drain or capacity
estimate, a consumed clean record, a deliberate reset or power-off),
alternating pages 7 and 10. Charge limit: as before (a mode write, a new
baseline: rare), alternating 8 and 11, plus one at each of the first two
starts. Balancing: five per save instead of four (hourly, after a knee
charge, 10 min after a new resistance window: at most about six an hour
while charging; and the first two starts), each page taking every other
save, so each page is written half as often as before (hourly: about
4 400 a year a page). The full-charge time (80..88) keeps one copy: a lost
record only restarts the full-charge request's count. The cost: about
2.3 KB of flash.

### 31. A foreign 0x35E counted as the inverter's keepalive (fixed)
**File:** `comms/can/task.rs` (`process_rx_frame`)

The single pack took 0x305 and 0x35E as the inverter's keepalive ("Pylon
inverters echo 0x35E", no source). 0x35E is a BMS's manufacturer frame:
in the emulator another BMS's 0x35E kept a lost GX looking alive for the
whole 720 s run, so DVCC never derated. C reads no inverter frame (empty
RX handlers in V1.43l and V1.5D; V1.43l never enables CAN reception).
Now 0x305 and 0x307, as bank mode: a Victron GX sends both about once a
second. An inverter that sends neither is simply never derated, as
before for inverters without 0x305.

### 32. Anyone in BLE range could write everything (fixed, deliberate)
**File:** `comms/modbus/handler.rs` (`refuse_on_port`); C 0x080093AC, 0x0800A004

C serves the BLE module (no PIN, no pairing) with the dispatcher of its
RS485 ports, so a phone in range could change the config, run the MOSFET
tests, power the pack off, enter the bootloader, and (OpenSeplos) reach
the bootloader update channel. Now BLE answers FC01 and FC04 only; every
other request gets exception 01 and nothing happens. The phone app's
monitoring is unchanged. (0xA008 over BLE is no longer a way back to
19200 baud: safe mode and the bootloader are.)

### 33. Repeated calibrations drift without end (fixed, deliberate)
**File:** `config/secondary.rs` (`bounds`); C 0x0800A774, 0x0800A6C4, 0x0800A714

C bounds each round only (cells within 50 mV, the current within 40 A),
so repeating 0x150F walks every cell reading ~50 mV a round, persisted
in the calibration page (a factory reset keeps it). Now cell gains
4500-5500 (±10 %); the current gain 10000-40000 and each round within
10 %; zero current only within ±2 A and the stored offset worth at most
2 A.

### 34. Every config save erased the pages (fixed, deliberate)
**File:** `config/store.rs` (`write_page`, `Coalesce`), `config/runtime.rs` (`save_primary`, `save_secondary`, `save_due`, `flush_pending`); C 0x08014690, 0x0800A634 (called from 0x0801235A, 0x080121D0, 0x0801299A, 0x080129B0, 0x08014614)

C saves inside the Modbus handler, at every write: two pages erased and
programmed (the CPU stalled ~40-80 ms) each time, so a tool repeating a
write, or writing in a loop, wears the page. Now a page that already
holds the same words is not written at all, and the saves of each page
pair (config; calibration/identity) are coalesced: the first is written
at once, as C, then at most one per 30 s (`store::MIN_INTERVAL_MS`, the
RTC capacity record's loss window); a write within the interval changes
the RAM copy at once (every reader and a read-back see it) and leaves the
newest page pending, written when the interval has run out (the persist
task, safe mode's loop: every 100 ms). A burst costs two saves, a flood at
most one erase per page per 30 s. The page written is the one C would have
written last.

A pending page is written before every deliberate end of the run:
`boot::deliberate_reset` (0x1518, 0x1519 before the marker erase so the
download races nothing, the persist task's `finish`, safe mode),
`shutdown::release_power_hold` (power-off, the AFE task's two), and the
task watchdog once it stops feeding. Not from the crash handlers (RAM may
be what crashed; a corrupt page with a good checksum would outlive the
reset): a crash, an IWDG reset with the persist task itself stalled, or
the cells cut off lose the writes of up to the last 30 s.

### 35. A failed current-sense read kept the last current (fixed)
**File:** `measure/fuel_gauge_task.rs`, `measure/current.rs` (`GaugeWatch`), `bms_task.rs` (`current_sense`); C 0x080119EC

C does not notice a failed fuel-gauge read: rt+0x98 keeps its last value
and no failure is raised. A frozen discharge current holds DISCHARGING,
where the charge FET stays on, the charge faults are not weighed and the
discharge direction releases OV every pass: overcharge until a restart.
A frozen charge current holds the discharge FET on and releases UV. Now,
after 10 failed read cycles (~1 s), the current is 0, the state idle,
failure 0x69 bit1 set (C's AFE failure bit: there is no current-sense
bit; no switch, no delay), both FETs off and CCL/DCL 0; BMS-Studio and
the GX show it as an AFE / internal failure, the log names the current
sense. It recovers after 10 good cycles; 60 s of it shuts the pack down
as any failure. Emulator: I2C 0x40 NACKed at 50 A discharge, both FETs
off within 1.9 s, back on 0.8 s after the reads return.

### 36. A short while charging was closed into again (fixed)
**File:** `alarms/current.rs` (`SC_HOLD_TICKS`), `outputs/mosfet_drive.rs` (`control`); C 0x0800E4DC, 0x0801066E, 0x0800E4B4, 0x0800E0A0

While the state is CHARGING, C turns the discharge FET on regardless; the
charge direction clears the short and its lock without counting a
release, and the precharge, left at step 2 with the output ratio at
1000, closes PA10 into the short about every 400 ms (~7 times) until the
state leaves CHARGING; the lock never builds. Now a new short is held
for 25 passes against the charge side, released and counted only by its
own timer (cfg+0x46), and keeps the discharge FET off while charging.

### 37. A failure froze the pack state; failures did not stop CCL (fixed)
**File:** `protection/faults.rs`, `comms/can/limits.rs` (`gate_limits`), `measure/afe.rs` (`STALE`); C 0x0800AB64, 0x08014AC8, 0x08008700

A failure that starts while discharging held the charge FET on until the
60 s shutdown, and NTC or aerosol failures left CCL up. Now a failure
that forces both sides off lets the state fall back to idle at the usual
±0.40 A once the current stopped (the two MOSFET failures keep C's
freeze; the FET rules are unchanged: the charge FET stays on while
discharging, as C, for its body diode). The DVCC build sends CCL 0 for
every failure but the discharge-MOSFET one and DCL 0 for every failure
but the charge-MOSFET one, and both 0 after 2 s without a good AFE read
(C raises the AFE failure only after ~25 s). `c-limits` keeps C's.

### 38. Task periods caught up after a stall (fixed)
**File:** `platform/cadence.rs`, `bms_task.rs`, `soc/system.rs`, `one_ms_task.rs`

embassy's `Ticker` ran every missed period back to back after a stall, so
pass-counted delays advanced without real time passing. Now the BMS and
SOC tasks drop missed passes beyond one period (logged), and the 1 ms
task catches up at most 100 ms (its delays count real ms, as C's TIM2
interrupt) and drops the rest.

### 39. The heater had no over-temperature interlock (fixed)
**File:** `outputs/mosfet_drive.rs` (`heater_blocked`); C 0x0800EA58

The heating request and the Modbus 0x1514 test switched PE12 on at any
temperature. Now both are blocked during a cell, ambient or MOSFET
over-temperature protection or an NTC failure; the cooling request
(cfg+0xD7 bit1, the same FET) is not.

### 40. Bank: unauthenticated pack-to-pack frames (partly fixed)
**File:** `bank/sysconfig.rs`, `bank/table.rs`, `bank/aggregate.rs`, `bank/node.rs`, `comms/can/bank_task.rs` (`SaveGate`); OpenSeplos only

Red team 2026-12-06: a WRITE was taken from any address 1-16 and every
block change saved cfg+0xD0 to flash (two page erases at the broadcast
rate); heartbeats from unused addresses counted as packs, multiplying the
bank CCL/DCL; a noisy bus made the master yield with no one to take over;
a pack lost with its FETs on dropped out of the limits after 11 s; a
duplicate NAME made packs ignore each other. Now: only packs heard
claiming count in n, at most the chain's count; WRITEs only from online,
claimed packs; block saves wait 3 s, at most every 10 s (EEPROM) and once
an hour (cfg+0xD0); the longest absorption at most 6 h; an error-passive
master keeps its role; a pack lost with its charge path open, or a
duplicate NAME, sets the bank CCL to 0 (0xA025 bits 5 and 1).
`bank_sim --attack fake|fake-claim|write|noise|dup` (all failed before,
0 violations after). Still open: a device that runs the whole protocol
(claims, heartbeats) is a pack; only authenticated frames (a MAC over a
bank key) would stop it.

### 41. Bank: a follower does not protect itself without a master (open)
**File:** `outputs/mosfet_drive.rs` (would be)

A follower that hears no master for some time could hold its own DVCC CCL
through its charge FET or limiter; today the master stops the bank's
charging instead (entry 40).

### 42. Fixed charge curve, not scaled to the pack (fixed)
**File:** `charge/derating.rs` (`ChargeCurve`), `comms/can/limits.rs` (`dvcc_config`); C 0x0801515e (the curve, tables 0x0801DC2E / 0x0801DC3E), 0x08014AC8

C caps the charge current at 100 % of 200 A (the 48200 board's rating) up
to 3420 mV, 50 % at 3450, 20 % at 3500, 0 at 3550, whatever the pack's
capacity, board or config. A 100 Ah pack gets twice the C-rate of a 200
Ah one; the 0 A point ignores the configured cell alarm; on the raw
voltage it cuts the current by I×R far from full. Fixed (2026-12-06,
default build): DVCC caps CCL with a backstop from the pack
(derating::ChargeCurve::Backstop): 1C of cfg+0xB0 up to 100 mV below
DVCC's cell stop, 0.3C at 50 mV, 0.1C at 10 mV, 0 at the stop. It is a
ceiling; the OVP taper, the top-cell regulation and the state-of-power
limit (charge::ccl) do the work. c-limits keeps C's curve; C's runtime
limit and cells-full latch at 3550 mV are unchanged in every build.

### 43. The charge limit ignores the cell's resistance (fixed, deliberate)
**File:** `charge/ccl.rs`, `outputs/balance_learn.rs`; OpenSeplos only (default build)

A curve on the raw highest cell reads I×R high (~1.2 mΩ per cell at
10-15 °C on the development pack: ~120 mV at 100 A) and cuts the current with
the cells far from full. Fixed (2026-12-06): from the resistance the
balancing learner measures (per 5 °C band, relative per cell, windows
during a protection or with any cell bleeding dropped), believed only
when it passes its checks (9 windows of this run, range by R x Ah,
spread, neighbouring band, change gate, cells ±50 %), DVCC gets the
backstop on the cell voltage less I×R (at most 30 mV, none from the
top-cell target up), the OVP taper on the same voltage, a state-of-power
limit (the current that settles the worst cell at the stop - 5 mV, with
the EKF's polarization still to come) and a cold C-rate limit (0.1C at
0 °C to 1C from 15 °C). Never above the backstop 30 mV lower, the
backstop itself from the top-cell target up. Anomalies (a band or cell
rejected, a cell's R rising from its baseline) are reported, not acted
on. Modbus 0xA009 (IR mode), 0xA00A (cold limit), 0xA00B (forget the
resistances), FC04 0xA060.. (the limiters and the model); replay on
batlog recordings `cargo ccl-replay`; test plan and results
`charge/CCL_TESTPLAN.md`, design `comms/can/VICTRON_CVL.md`.

### 44. Nothing held the limits to the board's rating (fixed)
**File:** `comms/can/limits.rs` (`BOARD_RATED_A`, `dvcc_config`), `config/write.rs` (`Rule::RequestCurrent`), `charge/ccl.rs` (`report`)

The configured request currents (cfg+0xCC / +0xCE) were the only cap on
DVCC's CCL / DCL, and nothing kept them within the 48200 board's 200 A;
the pack-scaled limiters showed more than the hardware carries (on the
development pack the backstop at 1C of 290 Ah = 290 A, the cold limit 272.6 A,
both below the configured 180 A in effect, but shown as such in HA).
Now DVCC takes the configured currents at most 200 A in both directions,
a config write with either above 200 A is refused (exception 03), and the
0xA060 block shows each limiter at most the configured current in force
(the binding code is from the uncapped values).

### 45. External switch off at power-on closed the FETs (fixed)
**File:** `power/key.rs` (start-up window), `power/shutdown.rs` (`switch_keeps_off`); C V1.43l 0x0800ED54, 0x0800E7E0, 0x0800EB9C, 0x08014900, 0x08010580

C (V1.43l and V1.5D, emulator 2026-12-06) counts PE11 low (an outside
source on the output terminals) as a power-on press. With cfg+0xDA bit2
set and the switch off (PE10 high), it still ends start-up in standby and
closes the FETs at 2.8 s; they open only after the switch's 1.5 s request
and the blocking 1.5 s LED pattern 0x08010580, at 5.95 s. After the
shutdown sequence's 60 s it returns to standby and closes them again,
about every 62 s, for as long as PE11 stays low. On the development pack with a
MultiPlus (2026-12-06, 3f0e593: OpenSeplos did the same, 1.5 s closed per
boot) this connected the battery briefly at every power-on, in a loop of
board power losses (inferred: with the rocker off the board runs only on
the output-side wake path, which collapses when the FETs open). Now
start-up ends in state 0x20 when the switch is off for the last 16 ms of
the window, and the pack stays off at the 60 s timeout while the
switch's request stands and PE10 is high. Switched on again, the pack
returns to standby as C does: at the timeout, or once the activation is
released. Emulator: with the switch off from power-on PA10/PA11/PD0 never
go high (75 s); a later switch-off behaves as before.
